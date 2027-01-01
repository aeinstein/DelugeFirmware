/*
 * Copyright © 2026 Synthstrom Audible Limited
 *
 * This file is part of The Synthstrom Audible Deluge Firmware.
 *
 * The Synthstrom Audible Deluge Firmware is free software: you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program.
 * If not, see <https://www.gnu.org/licenses/>.
 */

#include "drivers/usb/usb_drive.h"
#include "OSLikeStuff/scheduler_api.h"
#include "OSLikeStuff/timers_interrupts/clock_type.h"
#include "definitions.h"
#include "deluge.h"
#include "drivers/pic/pic.h"
#include "drivers/usb/usb_audio.h"
#include "drivers/usb/usb_drive_protocol.h"
#include "extern.h"
#include "gui/l10n/l10n.h"
#include "hid/button.h"
#include "hid/buttons.h"
#include "hid/display/display.h"
#include "hid/display/oled.h"
#include "hid/matrix/matrix_driver.h"
#include "io/midi/midi_engine.h"
#include "memory/memory_allocator_interface.h"
#include "model/sample/sample.h"
#include "playback/playback_handler.h"
#include "processing/engines/audio_engine.h"
#include "storage/audio/audio_file_manager.h"
#include "storage/storage_manager.h"
#include <cstring>
#include <utility>

extern "C" {
#include "RZA1/oled/oled_low_level.h"
#include "RZA1/sdhi/inc/sdif.h"
#include "RZA1/uart/sio_char.h"
#include "RZA1/usb/r_usb_basic/r_usb_basic_if.h"
#include "RZA1/usb/r_usb_basic/src/driver/inc/r_usb_basic_define.h"
#include "RZA1/usb/r_usb_basic/src/hw/inc/r_usb_bitdefine.h"
#include "drivers/ssi/ssi.h"
#include "drivers/usb/userdef/r_usb_paudio_config.h"
#include "drivers/usb/userdef/r_usb_pmsc_config.h"
#include "fatfs/diskio.h"

extern volatile uint32_t usbLock;
DWORD get_fat_from_fs(FATFS* fs, DWORD clst);
LBA_t clst2sect(FATFS* fs, DWORD clst);
DRESULT disk_read_without_streaming_first(BYTE pdrv, BYTE* buff, DWORD sector, UINT count);
extern BYTE diskStatus;
extern uint8_t usbCurrentlyInitialized;
extern uint16_t g_usb_usbmode;
extern uint16_t g_usb_peri_connected;
extern uint16_t g_usb_cstd_suspend_mode;

void setUSBPeripheralConfiguration(uint8_t which, bool highSpeed);

void usb_cstd_usb_task(void);
void usb_cstd_chg_curpipe(usb_utr_t* ptr, uint16_t pipe, uint16_t fifosel, uint16_t isel);
uint16_t usb_cstd_get_pid(usb_utr_t* ptr, uint16_t pipe);
uint16_t usb_cstd_port_speed(usb_utr_t* ptr, uint16_t port);
void usb_cstd_set_buf(usb_utr_t* ptr, uint16_t pipe);
void usb_cstd_set_nak(usb_utr_t* ptr, uint16_t pipe);
void usb_cstd_do_aclrm(usb_utr_t* ptr, uint16_t pipe);
void usb_pstd_set_stall(uint16_t pipe);
void usb_pstd_set_stall_pipe0(void);
uint16_t usb_pstd_ctrl_read(uint32_t bsize, uint8_t* table);
void usb_pstd_ctrl_end(uint16_t status);
uint8_t* usb_pstd_write_fifo(uint16_t count, uint16_t pipemode, uint8_t* write_p);
uint8_t* usb_pstd_read_fifo(uint16_t count, uint16_t pipemode, uint8_t* read_p);
void usb_pstd_detach_process(void);
void usb_pstd_self_clock(void);
void hw_usb_pset_dprpu(void);
uint16_t hw_usb_read_fifoctr(usb_utr_t* ptr, uint16_t pipemode);
uint16_t hw_usb_read_pipectr(usb_utr_t* ptr, uint16_t pipeno);
uint16_t hw_usb_read_frmnum(usb_utr_t* ptr);
void hw_usb_set_bval(usb_utr_t* ptr, uint16_t pipemode);
void hw_usb_set_bclr(usb_utr_t* ptr, uint16_t pipemode);
}

namespace {

using namespace deluge::usb_drive;
using deluge::hid::display::OLED;
using L10n = deluge::l10n::String;

constexpr uint16_t kPipeIn = USB_CFG_PMSC_PIPE_IN;
constexpr uint16_t kPipeOut = USB_CFG_PMSC_PIPE_OUT;

// How long the host can send no start-of-frame packets - which it does every millisecond, unless it's asleep - before
// we take it that we've been unplugged. (We can't tell from VBUS)
constexpr uint32_t kUnpluggedTicks = DELUGE_CLOCKS_PER * 3;
// How long to disconnect for, for the host to notice
constexpr uint32_t kDetachedTicks = DELUGE_CLOCKS_PER / 4;
// How long the user has to confirm that they want to end it without ejecting
constexpr uint32_t kConfirmTicks = DELUGE_CLOCKS_PER * 5;
// How long after the host's last write we take it that there are no more coming
constexpr uint32_t kWritingTicks = DELUGE_CLOCKS_PER * 2;
// How long a host that's agreed to high speed has to set us up before we take it that the connection's not good enough
// for that. It takes a fraction of a second
constexpr uint32_t kHighSpeedTicks = DELUGE_CLOCKS_PER * 5;
// How long the FIFO's status takes to be right after changing pipe, or after a packet's been read or written
constexpr uint32_t kFifoSettleTicks = DELUGE_CLOCKS_PER / 1000000;
constexpr uint32_t kFrontPanelTicks = DELUGE_CLOCKS_PER / 1000;

// The most any host asks for at once is usually 64kB or more
constexpr uint32_t kBufferSectors = 128;
PLACE_SDRAM_BSS alignas(CACHE_LINE_SIZE) uint8_t sectorBuffer[kBufferSectors * kSectorSize];

enum class End : uint8_t { NOT_YET, EJECTED, UNPLUGGED, BUTTON, CARD_REMOVED };

bool sharing = false;         // We're a drive to the host
uint32_t connectionCount = 0; // Bumped whenever anything the host was doing with us has been abandoned

bool ticksPassed(uint32_t since, uint32_t howMany) {
	return getSystemTicks() - since >= howMany;
}

void showText(L10n shortText, std::initializer_list<L10n> lines) {
	display->cancelPopup();
	if (display->haveOLED()) {
		OLED::clearMainImage();
		int32_t y = OLED_MAIN_TOPMOST_PIXEL + 3;
		for (L10n line : lines) {
			OLED::main.drawStringCentred(deluge::l10n::get(line), y, kTextSpacingX, kTextSpacingY);
			y += kTextSpacingY + 4;
		}
		OLED::markChanged();
	}
	else {
		display->setText(deluge::l10n::getView(shortText));
	}
}

void showSharing() {
	showText(L10n::STRING_FOR_USB_DRIVE_ACTIVE,
	         {L10n::STRING_FOR_USB_DRIVE, L10n::STRING_FOR_USB_DRIVE_ACTIVE, L10n::STRING_FOR_USB_DRIVE_HOW_TO_END});
}

void showConfirmation() {
	showText(L10n::STRING_FOR_USB_DRIVE_CONFIRM_END,
	         {L10n::STRING_FOR_USB_DRIVE_NOT_EJECTED, L10n::STRING_FOR_USB_DRIVE_CONFIRM_END});
}

void showStillWriting() {
	showText(L10n::STRING_FOR_USB_DRIVE_STILL_WRITING,
	         {L10n::STRING_FOR_USB_DRIVE_STILL_WRITING, L10n::STRING_FOR_USB_DRIVE_HOW_TO_END});
}

/// The buttons and display, without any of the UI behind them
class FrontPanel {
public:
	void service() {
		if (!ticksPassed(lastServiced_, kFrontPanelTicks)) {
			return;
		}
		lastServiced_ = getSystemTicks();

		if (display->haveOLED()) {
			OLED::sendMainImage(); // Does nothing once it's been sent
			oledRoutine();
		}
		PIC::flush();
		uartFlushIfNotSending(UART_ITEM_MIDI);

		uint8_t value;
		while (uartGetChar(UART_ITEM_PIC, (char*)&value)) {
			if (value == static_cast<uint8_t>(PIC::Response::NEXT_PAD_OFF)) {
				nextIsRelease_ = true;
			}
			else if (value == static_cast<uint8_t>(PIC::Response::NO_PRESSES_HAPPENING)) {
				missedAllReleased_ = true;
			}
			else if (value < static_cast<uint8_t>(PIC::kPadAndButtonMessagesEnd)) {
				// Ends on the release, so that nothing's left for the UI to make sense of afterwards
				if (value == deluge::hid::button::BACK || value == deluge::hid::button::SELECT_ENC) {
					if (!nextIsRelease_) {
						pressed_ = true;
					}
					else if (pressed_) {
						pressed_ = false;
						buttonUsed_ = true;
					}
				}
				nextIsRelease_ = false;
			}
			else if (display->haveOLED() && value == oledWaitingForMessage) {
				oledAcknowledgementReceived(value);
			}
		}
	}

	/// Whether BACK or SELECT has been pressed and released since last asked
	bool takeButtonUse() { return std::exchange(buttonUsed_, false); }

	/// Has the UI let go of anything that was released without it hearing
	void handBack() const {
		if (missedAllReleased_) {
			matrixDriver.noPressesHappening(false);
			Buttons::noPressesHappening(false);
		}
	}

private:
	uint32_t lastServiced_ = 0;
	bool nextIsRelease_ = false;
	bool pressed_ = false;
	bool buttonUsed_ = false;
	bool missedAllReleased_ = false;
};

class Card final : public Medium {
public:
	/// written is null if the card's not to be written to
	explicit Card(WrittenClusters* written) : written_(written) {}

	uint32_t numSectors() override {
		unsigned long sectors = 0;
		if (!StorageManager::checkSDInitialized() || sd_get_size(SD_PORT, &sectors, nullptr) != SD_OK) {
			return 0;
		}
		return sectors;
	}
	bool read(uint32_t sector, uint32_t count, uint8_t* destination) override {
		return disk_read_without_streaming_first(SD_PORT, destination, sector, count) == RES_OK;
	}
	bool writable() override { return written_ != nullptr; }
	bool write(uint32_t sector, uint32_t count, uint8_t const* source) override {
		written_->mark(sector, count); // Even if it fails, as it could have done some of it
		anyWritten_ = true;
		bool const success = disk_write(SD_PORT, source, sector, count) == RES_OK;
		lastWritten_ = getSystemTicks();
		return success;
	}

	[[nodiscard]] bool anyWritten() const { return anyWritten_; }
	[[nodiscard]] bool beingWritten() const { return anyWritten_ && !ticksPassed(lastWritten_, kWritingTicks); }

private:
	WrittenClusters* written_;
	bool anyWritten_ = false;
	uint32_t lastWritten_ = 0;
};

/// The bulk pipes, polled through CFIFO. Nothing else runs while the card's shared, so we can simply wait for each
/// packet - which keeps this clear of the driver's interrupt and transfer code, all of it cut down to suit MIDI
class BulkPipes final : public Port {
public:
	BulkPipes(FrontPanel& panel, Card const& card) : panel_(panel), card_(card) {}

	/// Everything until the next begin() is abandoned if the connection changes
	void begin() { connection_ = connectionCount; }

	/// Keeps everything that has to keep going going. Returns whether to carry on
	bool service() {
		usb_cstd_usb_task();
		panel_.service();

		if (messageShowing_ && ticksPassed(messageSince_, kConfirmTicks)) {
			messageShowing_ = confirming_ = false;
			showSharing();
		}
		if (panel_.takeButtonUse()) {
			if (g_usb_peri_connected && card_.beingWritten()) {
				confirming_ = false;
				messageShowing_ = true;
				messageSince_ = getSystemTicks();
				showStillWriting();
			}
			else if (confirming_ || !g_usb_peri_connected) { // With no computer there's nothing to interrupt
				end_ = End::BUTTON;
			}
			else {
				messageShowing_ = confirming_ = true;
				messageSince_ = getSystemTicks();
				showConfirmation();
			}
		}
		else if (!StorageManager::checkSDInitialized()) {
			end_ = End::CARD_REMOVED;
		}
		else if (unplugged()) {
			end_ = End::UNPLUGGED;
		}
		return end_ == End::NOT_YET && connection_ == connectionCount;
	}

	[[nodiscard]] End end() const { return end_; }

	/// Whether the host's set us up, and isn't asleep - when the USB module's clock is stopped
	[[nodiscard]] static bool ready() { return g_usb_peri_connected && g_usb_cstd_suspend_mode == 0; }

	[[nodiscard]] static bool highSpeed() { return usb_cstd_port_speed(USB_NULL, USB_NULL) == USB_HSCONNECT; }

	[[nodiscard]] size_t packetSize() const override { return highSpeed() ? 512 : 64; }

	std::optional<size_t> receive(uint8_t* packet) override {
		while (service()) {
			if (!ready()) {
				continue;
			}
			acceptIfIdle(kPipeOut);
			uint16_t const fifo = selectFifo(kPipeOut);
			if (!(fifo & USB_FRDY)) {
				continue;
			}
			size_t const length = std::min<size_t>(fifo & USB_DTLN, packetSize());
			if (length == 0) {
				hw_usb_set_bclr(USB_NULL, USB_CUSE);
			}
			else {
				usb_pstd_read_fifo(length, USB_CUSE, packet);
			}
			return length;
		}
		return std::nullopt;
	}

	bool send(uint8_t const* data, size_t length) override {
		size_t const fullPacket = packetSize(); // If this changes the connection has too, and we'll stop
		while (length != 0) {
			if (!service()) {
				return false;
			}
			if (!ready()) {
				continue;
			}
			// Both of the pipe's buffers can be filled at once, so the next packet's ready as soon as the host is
			while (length != 0 && (selectFifo(kPipeIn) & USB_FRDY)) {
				size_t const now = std::min(length, fullPacket);
				usb_pstd_write_fifo(now, USB_CUSE, const_cast<uint8_t*>(data));
				if (now < fullPacket) {
					hw_usb_set_bval(USB_NULL, USB_CUSE); // A full packet goes by itself
				}
				data += now;
				length -= now;
			}
			acceptIfIdle(kPipeIn);
		}
		return true;
	}

	bool stallIn() override {
		if (!waitUntilSent()) {
			return false;
		}
		stall(kPipeIn);
		while (usb_cstd_get_pid(USB_NULL, kPipeIn) & USB_PID_STALL) {
			if (!service()) {
				return false;
			}
		}
		return true;
	}

	void stallUntilReset() override {
		// The host clearing a halt doesn't count until it's reset us, which changes the connection
		while (service()) {
			if (ready()) {
				stall(kPipeIn);
				stall(kPipeOut);
			}
		}
	}

	/// Waits until the host's collected everything sent
	bool waitUntilSent() {
		while (service()) {
			if (ready() && !(hw_usb_read_pipectr(USB_NULL, kPipeIn) & (USB_INBUFM | USB_PBUSY))) {
				return true;
			}
		}
		return false;
	}

	/// The host's abandoned what it was doing. Halts are left for it to clear
	static void clearBuffers() {
		usb_cstd_chg_curpipe(USB_NULL, USB_PIPE0, USB_CUSE, USB_FALSE); // Not while a FIFO port has them
		for (uint16_t pipe : {kPipeIn, kPipeOut}) {
			usb_cstd_set_nak(USB_NULL, pipe);
			usb_cstd_do_aclrm(USB_NULL, pipe);
		}
	}

private:
	// Returns the FIFO's status, for that pipe
	static uint16_t selectFifo(uint16_t pipe) {
		usb_cstd_chg_curpipe(USB_NULL, pipe, USB_CUSE, USB_FALSE);
		uint32_t const start = getSystemTicks();
		while (!ticksPassed(start, kFifoSettleTicks)) {}
		return hw_usb_read_fifoctr(USB_NULL, USB_CUSE);
	}

	static void acceptIfIdle(uint16_t pipe) {
		if (usb_cstd_get_pid(USB_NULL, pipe) == USB_PID_NAK) {
			usb_cstd_set_buf(USB_NULL, pipe);
		}
	}

	static void stall(uint16_t pipe) {
		if (!(usb_cstd_get_pid(USB_NULL, pipe) & USB_PID_STALL)) {
			usb_cstd_set_nak(USB_NULL, pipe);
			usb_pstd_set_stall(pipe);
		}
	}

	// Whether the host was there, but hasn't been for a while
	bool unplugged() {
		bool const awake = g_usb_cstd_suspend_mode == 0;
		if (g_usb_peri_connected) {
			everConnected_ = true;
		}
		uint16_t const frame = awake ? (hw_usb_read_frmnum(USB_NULL) & USB_FRNM) : lastFrame_;
		if (!everConnected_ || frame != lastFrame_) {
			lastFrame_ = frame;
			lastFrameTicks_ = getSystemTicks();
			return false;
		}
		return ticksPassed(lastFrameTicks_, kUnpluggedTicks);
	}

	FrontPanel& panel_;
	Card const& card_;
	End end_ = End::NOT_YET;
	bool messageShowing_ = false; // Instead of the usual one
	bool confirming_ = false;
	uint32_t messageSince_ = 0;
	uint32_t connection_ = 0;
	bool everConnected_ = false;
	uint16_t lastFrame_ = 0;
	uint32_t lastFrameTicks_ = 0;
};

// Disconnects from the host, then connects again as something else
void reconnectAs(bool drive, bool highSpeed, FrontPanel& panel) {
	usb_pstd_self_clock();     // With no host its clock's stopped, and then selecting a pipe would never finish
	usb_pstd_detach_process(); // With the pipes still set up as they were
	uint8_t usual = 0;         // What we are when we aren't a drive
	if (drive != sharing) {
		usual = usbAudioSetPaused(drive);
	}
	setUSBPeripheralConfiguration(drive ? USB_PAUDIO_CONFIG_DRIVE : usual, highSpeed);
	sharing = drive;

	uint32_t const start = getSystemTicks();
	while (!ticksPassed(start, kDetachedTicks)) {
		usb_cstd_usb_task();
		panel.service();
	}
	// Detaching stopped the transceiver's clock. The pull-up goes on even with no cable, ready for when there is one:
	// VBUS can't be trusted to say
	usb_pstd_self_clock();
	hw_usb_pset_dprpu();
}

void silenceEverything() {
	if (playbackHandler.isEitherClockActive()) {
		playbackHandler.endPlayback();
	}
	AudioEngine::killAllVoices();
	midiEngine.flushMIDI();
	// Long enough for the voices to fade, and for the note-offs and gates to go out
	uint32_t const start = getSystemTicks();
	while (!ticksPassed(start, DELUGE_CLOCKS_PER / 10)) {
		routineForSD();
	}
	// The codec's going to go round and round whatever's in here
	std::memset(getTxBufferStart(), 0, (uint32_t)getTxBufferEnd() - (uint32_t)getTxBufferStart());
}

/// Whether a file starts where it did, with nothing in it written to
bool isFileUnchanged(FIL const& file, uint32_t firstSector, WrittenClusters const& written) {
	uint32_t const clusterBytes = fileSystem.csize * 512;
	uint32_t const numClusters = (file.obj.objsize + clusterBytes - 1) / clusterBytes;
	uint32_t cluster = file.obj.sclust;
	for (uint32_t c = 0; c < numClusters; c++) {
		if (cluster < 2 || cluster >= fileSystem.n_fatent) {
			return false;
		}
		uint32_t const sector = clst2sect(&fileSystem, cluster);
		if ((c == 0 && sector != firstSector) || written.contains(sector)) {
			return false;
		}
		cluster = get_fat_from_fs(&fileSystem, cluster);
	}
	return numClusters != 0;
}

// Nothing the Deluge remembers about what's where on the card can be used any more
void forgetCard(WrittenClusters const& written) {
	// Any Samples still in use whose files have been written over. Their song, if it's loaded again, will then get
	// what's there now
	audioFileManager.detachAudioFiles([&](AudioFile& file) {
		if (!AudioFile::isSample(&file)) {
			return false;
		}
		auto& clusters = static_cast<Sample&>(file).clusters;
		for (int32_t c = 0; c < clusters.getNumElements(); c++) {
			if (written.contains(clusters.getElement(c)->sdAddress)) {
				return true;
			}
		}
		return false;
	});

	// Then as if the card had been taken out and put back. If this fails, it's tried again until it works
	audioFileManager.setCardEjected(); // Nothing's loaded from the card until that's been done
	diskStatus |= STA_NOINIT;
	if (Error error = StorageManager::initSD(); error != Error::NONE) {
		display->displayError(error);
		return;
	}
	// And any whose files turned out to have gone or moved. WaveTables are entirely in memory, so carry on working
	audioFileManager.detachAudioFiles([&](AudioFile& file) {
		if (AudioFile::isSample(&file)) {
			return static_cast<Sample&>(file).unloadable;
		}
		return !AudioFileManager::matchesFileOnCard(
		    file, [&](FIL const& onCard) { return isFileUnchanged(onCard, file.firstSector, written); });
	});
}

} // namespace

void deluge::usb_drive::run() {
	if (sdRoutineLock || currentlyAccessingCard || usbLock) {
		return;
	}
	if (!usbCurrentlyInitialized || g_usb_usbmode == USB_HOST) {
		display->displayPopup(l10n::get(L10n::STRING_FOR_USB_DRIVE_HOSTING));
		return;
	}
	if (AudioEngine::firstRecorder != nullptr) { // Including one that's still being written to the card
		display->displayPopup(l10n::get(L10n::STRING_FOR_RECORDING_IN_PROGRESS));
		return;
	}
	if (Error error = StorageManager::initSD(); error != Error::NONE) {
		display->displayError(error);
		return;
	}

	// Without this, or if the card's locked or has no filesystem we know, it's read-only
	void* writtenBits = nullptr;
	if (fileSystem.fs_type != 0 && !(disk_status(SD_PORT) & STA_PROTECT)) {
		uint32_t const size = (fileSystem.n_fatent + 7) / 8;
		writtenBits = allocLowSpeed(size);
		if (writtenBits != nullptr) {
			std::memset(writtenBits, 0, size);
		}
	}
	// FatFs's count of clusters includes two that don't exist
	WrittenClusters written(static_cast<uint8_t*>(writtenBits), fileSystem.n_fatent - 2, fileSystem.database,
	                        fileSystem.csize);

	silenceEverything();

	// These keep everything else off the card and the USB port. Waiting for the card becomes plain waiting, too, rather
	// than running the audio routine and UI in the meantime
	sdRoutineLock = true;
	usbLock = 1;

	showSharing();

	FrontPanel panel;
	reconnectAs(true, true, panel);

	Card card(writtenBits != nullptr ? &written : nullptr);
	BulkPipes pipes(panel, card);
	Drive drive(card, pipes, sectorBuffer, kBufferSectors);
	bool tryingHighSpeed = true;
	uint32_t lastNotWaiting = getSystemTicks();
	while (pipes.end() == End::NOT_YET && !drive.ejected()) {
		pipes.begin();
		if (BulkPipes::ready()) {
			tryingHighSpeed = false;
			drive.doCommand();
			continue;
		}
		pipes.service();
		if (!tryingHighSpeed || !BulkPipes::highSpeed()) {
			lastNotWaiting = getSystemTicks();
		}
		else if (ticksPassed(lastNotWaiting, kHighSpeedTicks)) {
			tryingHighSpeed = false;
			reconnectAs(true, false, panel);
		}
	}
	if (drive.ejected()) {
		pipes.waitUntilSent(); // Let the host know it worked
	}

	reconnectAs(false, false, panel);

	usbLock = 0;
	sdRoutineLock = false;
	panel.handBack();
	ignoreForStats(); // Or the scheduler would think this task always takes this long

	if (card.anyWritten()) {
		forgetCard(written);
	}
	if (writtenBits != nullptr) {
		delugeDealloc(writtenBits);
	}
	if (pipes.end() == End::CARD_REMOVED) {
		display->displayError(Error::SD_CARD_NOT_PRESENT);
	}
}

extern "C" void usbDriveConnectionChanged(void) {
	connectionCount++;
}

extern "C" bool usbDriveClassRequest(uint16_t type, uint16_t value, uint16_t index, uint16_t length) {
	constexpr uint16_t kGetMaxLun = 0xFEA1;
	constexpr uint16_t kReset = 0xFF21;
	static uint8_t maxLun[4];

	if (!sharing || index != USB_PMSC_INTERFACE) {
		return false;
	}
	if (type == kGetMaxLun && value == 0 && length == 1) {
		maxLun[0] = 0;
		usb_pstd_ctrl_read(1, maxLun);
	}
	else if (type == kReset && value == 0 && length == 0) {
		BulkPipes::clearBuffers();
		connectionCount++;
		usb_cstd_set_buf(USB_NULL, USB_PIPE0);
		usb_pstd_ctrl_end(USB_CTRL_END);
	}
	else {
		usb_pstd_set_stall_pipe0();
	}
	return true;
}
