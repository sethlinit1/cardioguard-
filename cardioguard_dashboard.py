import sys  # Pass startup arguments to Qt and return the exit status
import asyncio  # Run Bluetooth tasks while waiting for the device to respond
import threading  # Keep Bluetooth communication on a separate thread from the window
import queue  # Pass readings and button events safely between threads
import time  # Measure elapsed time for connection checks and heartbeat timing
import csv  # Read and write ECG recordings as rows of values
import json  # Store information about each recording alongside its samples

from pathlib import Path  # Build paths to recordings and exported images
from datetime import datetime  # Use the computer clock to label saved sessions
from collections import deque

import numpy as np  # Calculate signal statistics and work with arrays of ECG samples
from scipy.signal import sosfilt_zi  # Initialise the filter using the first input level

from scipy.signal import (
    butter, sosfilt,  # Design and apply the high-pass and low-pass filters
    iirnotch, lfilter,  # Design the mains noise filter and apply it to each sample
    lfilter_zi, savgol_coeffs,  # Initialise the notch filter and calculate smoothing weights
    find_peaks  # Locate possible heartbeats in the processed signal
)

from bleak import BleakScanner, BleakClient  # Find the Bluetooth device and exchange data with it

from PySide6.QtWidgets import (  # Build the dashboard, controls and file selection windows
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout, QLabel,
    QPushButton, QInputDialog, QFrame,
    QGridLayout, QComboBox, QCheckBox,
    QSlider, QStackedWidget, QMessageBox,
    QFileDialog
)

from PySide6.QtCore import QTimer, Qt  # Schedule screen updates and handle Qt interface settings

import pyqtgraph as pg  # Draw live and recorded ECG waveforms



FS = 250  # The Arduino sends 250 raw samples per second

DISPLAY_SECONDS = 5  # Each sweep of the live graph covers five seconds

BPM_CALCULATION_SECONDS = 4  # Use the most recent four seconds of beats to estimate heart rate
BPM_DISPLAY_INTERVAL = 4  # Wait four seconds between displayed BPM updates

RAPID_BPM_CHANGE = 15  # Check large changes of 15 beats per minute or more before displaying them
BPM_STABILITY_COUNT = 2  # Require two similar estimates before accepting a sudden change

PEAK_BUFFER_SECONDS = 5  # Search the last five seconds of filtered ECG for peaks

MIN_RR = 0.30  # Ignore intervals shorter than 0.30 seconds between peaks
MAX_RR = 2.00  # Exclude intervals longer than two seconds from the calculation

RR_VARIATION_LIMIT = 0.20  # Flag an irregular pattern when the variation exceeds 20% of the mean interval

PREMATURE_RATIO = 0.75  # Treat an interval below 75% of the previous median as unusually short
PREMATURE_CONFIRMATION_COUNT = 2  # Require two qualifying checks before showing the possible premature beat warning
FREQUENT_PREMATURE_RATIO = 0.30  # The frequent warning also requires at least 30% short intervals

QUALITY_WINDOW_SECONDS = 2  # Examine two seconds of raw ECG at a time

NOISE_RATIO_LIMIT = 0.9  # Limit the size of rapid changes relative to the overall signal variation
BASELINE_RATIO_LIMIT = 0.8  # Defined here but unused by the current quality check

QUALITY_CONFIRM_SECONDS = 2  # Require two seconds of acceptable signal before starting rhythm analysis
QUALITY_CHECK_INTERVAL = 0.33  # Check signal quality roughly three times per second

FILTERED_SEND_HZ = 50  # Return 50 filtered graph points per second to the Arduino display




CONTACT_WINDOW = 100  # Keep the last 100 lead checks, covering 0.4 seconds at 250 Hz


CONTACT_DISCONNECT_THRESHOLD = 75  # Confirm contact loss when at least 75 checks flag a loose lead


CONTACT_RECONNECT_THRESHOLD = 10  # Restore contact when at most 10 checks still flag a loose lead



BT05_ADDRESS = "3C:A3:08:AB:4D:50"  # Use the address of the BT05 fitted to this device

BLE_SCAN_TIMEOUT = 5.0  # Search for the module for up to five seconds
BLE_CONNECT_TIMEOUT = 8.0  # Allow eight seconds to establish the Bluetooth connection

HM10_SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"  # Service identifier retained for reference, the connection searches for FFE1 directly
HM10_CHAR_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"  # FFE1 identifies the data channel used in both directions



class BLEWorker:  # Manage Bluetooth separately so connection delays do not freeze the dashboard

    def __init__(self, rx_queue):

        self.rx_queue = rx_queue  # Share the incoming sample queue with the main window

        self.loop = None
        self.thread = None
        self.client = None

        self.connected = False  # Start disconnected until the module responds
        self.running = True

        self.rx_buffer = bytearray()  # Keep partial ECG frames between Bluetooth notifications
        self.expected_seq = None  # Check the next frame number to detect missing data
        self.pending_event = None  # Hold the first byte of a two-byte Arduino event
        self.waiting_header = True

        self.notification_count = 0
        self.decoded_sample_count = 0

        self.status = "Searching"

        self.control_queue = queue.Queue()  # Deliver Arduino button presses and modem updates to the dashboard



        self.loss_events = 0
        self.gaps = dict(uno=0, block=0, framing=0, crc=0, event=0, queue=0)  # Count missing data separately for each cause
        self.beep_ack = 0  # Count confirmations that the Arduino started a beep
        self.beep_sent = 0  # Count beep commands sent by Python
        self.lead_p = self.lead_m = 0  # Count positive and negative lead warnings separately
        self.last_reason = "startup"
        self.last_rx = 0.0  # Remember when the last complete ECG frame arrived

        self.filtered_pending = bytearray()  # Collect several graph points before writing to the TFT
        self.filtered_future = None
        self.filtered_seq = 0  # Number outgoing points so the TFT can spot missing values

        self.tft_stream_enabled = True  # Enable the filtered waveform on the Arduino screen at startup

        self.connection_epoch = 0  # Give each connection attempt its own number to reject old messages
        self.write_lock = None

    def start(self):  # Start the Bluetooth worker without blocking the window

        self.thread = threading.Thread(
            target=self.run_thread,
            daemon=True  # Allow the background thread to exit when the application closes
        )

        self.thread.start()

    def run_thread(self):  # Set up the background thread for asynchronous Bluetooth tasks

        self.loop = asyncio.new_event_loop()

        asyncio.set_event_loop(self.loop)

        self.write_lock = asyncio.Lock()  # Send only one Bluetooth message at a time

        try:
            self.loop.run_until_complete(
                self.reconnect_loop()
            )

        except Exception as e:
            print("BLE THREAD ERROR:", repr(e))

        finally:
            if self.loop and not self.loop.is_closed():
                self.loop.close()


    async def reconnect_loop(self):  # Continue trying to reconnect while the program is running

        while self.running:

            self.status = "Searching"

            self.connection_epoch += 1  # Invalidate writes left over from the previous connection

            self.rx_buffer.clear()  # Discard partial data from the previous device session

            self.expected_seq = None
            self.pending_event = None
            self.waiting_header = True


            self.last_rx = 0.0

            await self.ble_main()

            self.connected = False
            self.status = "Disconnected"

            self.control_queue.put(
                ("link_lost", 0)
            )

            if self.running:
                await asyncio.sleep(2)

    async def find_hm10(self):  # Look for this particular module by its Bluetooth address

        print("\nSearching for CARDIOGUARD BT05...")

        try:

            device = await BleakScanner.find_device_by_address(
                BT05_ADDRESS,
                timeout=BLE_SCAN_TIMEOUT
            )

            if device is None:  # End this attempt if the scan found no matching device

                print("CARDIOGUARD BT05 not found.")

                return None

            print("\nCARDIOGUARD BT05 FOUND!")
            print("Name:", repr(device.name))
            print("Address:", device.address)

            return device

        except Exception as e:

            print("BLE DISCOVERY ERROR:", repr(e))

            return None

    async def ble_main(self):  # Manage one connection from discovery through disconnection

        selected = await self.find_hm10()

        if selected is None:

            print("BLE ERROR: BT05 was not found.")

            return

        try:

            self.status = "Connecting"

            print("\nConnecting to CARDIOGUARD BT05...")

            self.client = BleakClient(  # Create the connection using the device found by the scanner
                selected,
                timeout=BLE_CONNECT_TIMEOUT
            )

            await self.client.connect()

            if not self.client.is_connected:

                print("BLE connection failed.")

                return

            characteristic = None

            for service in self.client.services:

                for char in service.characteristics:

                    if char.uuid.lower() == HM10_CHAR_UUID.lower():  # Find the channel that carries ECG readings and commands

                        characteristic = char

                        break

                if characteristic is not None:
                    break

            if characteristic is None:  # Stop if the module does not provide the expected channel

                print("ERROR: FFE1 characteristic not found.")

                return

            await self.client.start_notify(  # Ask the BT05 to forward new data to the notification handler
                characteristic,
                self.notification_handler
            )

            self.connected = True  # Mark the link ready after finding the data channel

            self.status = "Connected"

            self.control_queue.put(
                ("link_up", 0)
            )

            print("BLE CONNECTED!")
            print("FFE1 FOUND")
            print("Properties:", characteristic.properties)
            print("ECG BLE RECEIVING STARTED")

            started = time.monotonic()
            while self.running and self.client.is_connected:
                if time.monotonic() - (self.last_rx or started) > 6.0:  # Reconnect if no valid ECG frame arrives for six seconds
                    print("No decoded ECG for 6 s. Reconnecting BLE.")
                    break

                await asyncio.sleep(0.1)

        except Exception as e:

            print("BLE ERROR:", repr(e))

        finally:

            self.connected = False

            try:

                if self.client and self.client.is_connected:

                    await self.client.disconnect()

            except Exception:

                pass

            print("BLE DISCONNECTED")


    def note_gap(self, kind):  # Record why the incoming signal was interrupted
        self.gaps[kind] += 1
        self.last_reason = kind
        self.loss_events += 1

    def enqueue_sample(self, sample):  # Pass a decoded sample to the dashboard for processing

        try:

            self.rx_queue.put_nowait(sample)

        except queue.Full:

            self.note_gap("queue")

            while True:

                try:

                    self.rx_queue.get_nowait()

                except queue.Empty:

                    break

            self.rx_queue.put_nowait(
                (None, False, False)
            )


    def reject_frame(self, reason):  # Discard an incomplete or damaged frame and wait for the next header
        self.note_gap(reason)
        self.enqueue_sample((None, False, False))
        self.rx_buffer.clear()
        self.expected_seq = None
        self.waiting_header = True

    def notification_handler(self, sender, data):  # Reassemble ECG frames even when Bluetooth splits them across notifications
        self.notification_count += 1
        buf = self.rx_buffer
        for v in data:
            if self.pending_event is not None:  # Check whether this byte completes an Arduino control event
                event = self.pending_event
                self.pending_event = None
                if v == (0xC0 | event):  # Both event bytes must contain the same event number
                    if event == 23:  # Event 23 means the Arduino missed an ECG sample
                        self.reject_frame("uno")
                    elif event == 24:  # Event 24 confirms that the buzzer started
                        self.beep_ack += 1
                    elif 1 <= event <= 13 or 20 <= event <= 22:  # Pass device controls and SMS updates to the window
                        self.control_queue.put(("device", event))
                    continue
                self.reject_frame("event")
            if v >= 0xE0:
                self.pending_event = v & 31  # Keep the event number from the lowest five bits
                continue
            if v >= 0xC0:
                self.reject_frame("event")
                continue
            if v >= 0x80:  # An ECG header marks the start of a new frame
                if buf:
                    self.reject_frame("framing")
                self.waiting_header = False
                buf.append(v)
                continue
            if not buf:
                if not self.waiting_header:
                    self.reject_frame("framing")
                continue
            if (len(buf) >= 21 and v > 15) or (len(buf) % 2 == 0 and v > 31):
                self.reject_frame("framing")
                continue
            buf.append(v)
            if len(buf) < 23:  # Wait for the header, ten two-byte readings and two checksum bytes
                continue
            crc = 0  # Recalculate the error check from the received data
            for part in buf[:21]:
                crc ^= part
                for _ in range(8):
                    crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
            if crc != (buf[21] | (buf[22] << 4)):  # Reject the frame if the calculated and received checksums differ
                self.reject_frame("crc")
                continue
            seq = buf[0] & 63  # Extract the six-bit frame number from the header
            if self.expected_seq is not None and seq != self.expected_seq:  # A skipped number indicates a missing block of samples
                self.note_gap("block")
                self.enqueue_sample((None, False, False))
            self.expected_seq = (seq + 1) & 63  # Wrap from frame 63 back to frame 0
            self.last_rx = time.monotonic()  # Reset the connection timeout after a valid frame
            for k in range(1, 21, 2):
                word = buf[k] | (buf[k+1] << 7)  # Reassemble the ECG value and lead flags from two bytes
                lp, lm = bool(word & 1024), bool(word & 2048)  # Bits 10 and 11 report the two AD8232 lead signals
                self.lead_p += int(lp)
                self.lead_m += int(lm)
                self.enqueue_sample((word & 1023, lp, lm))
                self.decoded_sample_count += 1  # Count valid samples for the live data rate
            buf.clear()


    def send_text(self, message):  # Schedule a text command from the dashboard on the Bluetooth thread

        if not self.connected or self.loop is None:

            print(
                "BLE TEXT NOT SENT:",
                repr(message),
                "| connected:",
                self.connected
            )

            return

        if self.loop.is_closed():

            return

        asyncio.run_coroutine_threadsafe(
            self._send_text(
                message,
                self.connection_epoch,
                time.monotonic()
            ),
            self.loop
        )

    async def _send_text(self, message, epoch, queued):  # Send commands in order and discard messages from old connections

        try:

            async with self.write_lock:

                if (
                    epoch != self.connection_epoch
                    or not self.client
                    or not self.client.is_connected
                ):

                    return


                if (
                    message == "BEEP\n"
                    and time.monotonic() - queued > 0.15  # Discard a beep delayed by more than 150 milliseconds
                ):

                    return

                data = message.encode("ascii")  # Convert the command into bytes the Arduino can read

                chunk_size = 20  # Split long commands into 20-byte Bluetooth writes

                for i in range(0, len(data), chunk_size):

                    chunk = data[i:i + chunk_size]

                    if (
                        epoch != self.connection_epoch
                        or not self.client.is_connected
                    ):

                        return

                    await self.client.write_gatt_char(
                        HM10_CHAR_UUID,
                        chunk,
                        response=False  # Send without waiting for a separate write acknowledgement
                    )


                    if i + chunk_size < len(data):

                        await asyncio.sleep(0.025)

                if message == "BEEP\n":
                    self.beep_sent += 1  # Track sent beeps for comparison with Arduino confirmations
                elif not message.startswith("UI,"):
                    print("BLE TEXT SENT:", repr(message))

        except Exception as e:

            print("BLE TEXT SEND ERROR:", repr(e))


    def send_filtered(self, value):  # Prepare a filtered graph point for the TFT display

        if not self.tft_stream_enabled:

            self.filtered_pending.clear()  # Drop unsent points when the display stream is switched off

            return

        if (
            not self.connected
            or self.loop is None
            or self.loop.is_closed()
        ):

            self.filtered_pending.clear()

            return

        value = max(  # Keep the point inside the range that fits in the outgoing packet
            -32768,
            min(32767, int(value))
        ) & 0xFFFF

        self.filtered_pending.extend(  # Pack the graph marker, point number and value into bytes
            (
                0xF2,
                self.filtered_seq,
                value & 0xFF,
                value >> 8
            )
        )

        self.filtered_seq = (
            self.filtered_seq + 1
        ) & 0xFF


        if len(self.filtered_pending) >= 12:  # Three four-byte graph points are enough for one batch

            if (
                self.filtered_future is not None
                and not self.filtered_future.done()
            ):

                self.filtered_pending = (
                    self.filtered_pending[-16:]
                )

                return

            packet = bytes(self.filtered_pending)  # Freeze the current batch before clearing the working buffer

            self.filtered_pending.clear()

            self.filtered_future = (
                asyncio.run_coroutine_threadsafe(
                    self._send_packet(
                        packet,
                        self.connection_epoch
                    ),
                    self.loop
                )
            )

    async def _send_packet(self, packet, epoch):  # Write a graph packet using the same connection as the text commands

        try:

            async with self.write_lock:

                if (
                    epoch != self.connection_epoch
                    or not self.client
                    or not self.client.is_connected
                ):

                    return

                await self.client.write_gatt_char(
                    HM10_CHAR_UUID,
                    packet,
                    response=False
                )

        except Exception as e:

            print("BLE FILTER WRITE ERROR:", repr(e))

    def stop(self):  # Stop further connection attempts when the window closes

        self.running = False



class CardioGuard(QMainWindow):  # Combine live analysis, simulation, recording and playback in one window

    def __init__(self):

        super().__init__()

        self.setWindowTitle("CARDIOGUARD")

        self.setGeometry(60, 60, 1200, 800)


        self.raw_buffer = []  # Keep original Arduino readings for signal quality checks
        self.filtered_buffer = []  # Keep the cleaned waveform for peak detection and plotting
        self.time_buffer = []  # Store sample times alongside the waveform values

        self.sample_count = 0  # Count processed samples to measure time independently of screen refreshes


        self.sos_hp = butter(  # Reduce slow movement of the ECG baseline below 0.5 Hz
            4, 0.5,
            btype="highpass",
            fs=FS,
            output="sos"
        )

        self.sos_lp = butter(  # Reduce high-frequency noise above 40 Hz
            4, 40,
            btype="lowpass",
            fs=FS,
            output="sos"
        )

        self.hp_state = np.zeros(  # Keep the high-pass filter history between successive samples
            (self.sos_hp.shape[0], 2)
        )

        self.lp_state = np.zeros(  # Keep the low-pass filter history between successive samples
            (self.sos_lp.shape[0], 2)
        )

        self.notch_b, self.notch_a = iirnotch(  # Suppress electrical interference near 50 Hz
            50, 30, FS  # Use a quality factor of 30 to target a narrow frequency band
        )

        self.notch_state = lfilter_zi(
            self.notch_b,
            self.notch_a
        ) * 0

        self.sg_window = 15  # Use the latest 15 filtered readings for smoothing

        self.sg_coefficients = savgol_coeffs(  # Calculate the weights for a cubic Savitzky-Golay smoothing filter
            self.sg_window,
            3,
            pos=self.sg_window - 1  # Evaluate the smoothed value at the latest sample
        )

        self.sg_buffer = []


        self.graph = pg.PlotWidget()  # Create the graph for the live ECG

        self.graph.setBackground("black")

        self.graph.showGrid(
            x=True,
            y=True,
            alpha=0.22
        )

        self.graph.setLabel(
            "left",
            "Filtered ADC units"
        )

        self.graph.setLabel(
            "bottom",
            "Time (s)"
        )

        self.graph.setXRange(
            0,
            DISPLAY_SECONDS,
            padding=0
        )

        self.graph.setYRange(
            -500,
            500,
            padding=0
        )

        self.graph.getPlotItem().hideButtons()

        self.sweep_samples = int(  # Reserve enough points for a five-second sweep
            FS * DISPLAY_SECONDS
        )

        self.sweep_x = np.linspace(  # Set horizontal positions in seconds
            0,
            DISPLAY_SECONDS,
            self.sweep_samples,
            endpoint=False
        )

        self.sweep_values = np.full(  # Begin with an empty waveform until samples arrive
            self.sweep_samples,
            np.nan,
            dtype=float
        )

        self.sweep_index = 0  # Track the next position to update on the graph

        self.curve_left = self.graph.plot(  # Draw the newly updated part of the sweep
            pen=pg.mkPen(width=1)
        )

        self.curve_right = self.graph.plot(  # Keep the previous sweep visible ahead of the moving gap
            pen=pg.mkPen(width=1)
        )


        self.electrode_label = QLabel(  # Show whether both electrode leads have contact
            "ELECTRODES: CHECKING..."
        )

        self.quality_label = QLabel(  # Show whether the signal is ready for analysis
            "SIGNAL QUALITY: CHECKING..."
        )

        self.bpm_label = QLabel("BPM: --")  # Show dashes until a heart rate is available

        self.condition_label = QLabel(
            "CONDITION: --"
        )

        self.rhythm_label = QLabel(  # Show the rhythm pattern calculated from beat spacing
            "RHYTHM: --"
        )

        self.warning_label = QLabel(  # Display the short-interval warning separately from heart rate
            "WARNING: --"
        )

        labels = [
            self.electrode_label,
            self.quality_label,
            self.bpm_label,
            self.condition_label,
            self.rhythm_label,
            self.warning_label
        ]


        self.pause_button = QPushButton(
            "Pause analysis"
        )

        self.reset_button = QPushButton(
            "Reset view"
        )

        self.pause_button.clicked.connect(  # Connect the pause button to the analysis controls
            self.toggle_pause
        )

        self.reset_button.clicked.connect(  # Reset the visible graph when the user clicks reset
            self.reset_view
        )

        self.bt_label = QLabel(  # Show the Bluetooth link status
            "Bluetooth: Searching"
        )

        self.indicator = QLabel("●  ●")

        self.source_label = QLabel("LIVE ECG")  # Identify whether readings come from electrodes or a simulation

        self.advice_label = QLabel(
            "Waiting for valid ECG data."
        )

        self.advice_label.setWordWrap(True)

        self.sms_label = QLabel(  # Display the latest SMS status reported by the Arduino
            "SMS: No result received"
        )

        self.rec_label = QLabel(
            "Recording: Idle"
        )

        self.record_button = QPushButton(
            "Start recording"
        )

        self.record_button.clicked.connect(  # Use the same button to start and stop a recording
            self.toggle_recording
        )

        self.history_combo = QComboBox()  # List previously saved sessions

        self.history_button = QPushButton(
            "View recording"
        )

        self.history_button.clicked.connect(  # Open the recording selected in the list
            self.open_selected_recording
        )

        self.snapshot_button = QPushButton(
            "Save dashboard PNG"
        )

        self.snapshot_button.clicked.connect(  # Save a picture of the dashboard
            self.save_snapshot
        )

        self.delete_record_button = QPushButton(
            "Delete recording"
        )

        self.delete_record_button.clicked.connect(  # Ask for confirmation before removing a recording
            self.delete_selected_recording
        )


        self.tft_stream_checkbox = QCheckBox(
            "Send ECG trace to TFT"
        )

        self.tft_stream_checkbox.setChecked(True)  # Start with the Arduino waveform enabled

        self.tft_stream_checkbox.setToolTip(
            "Disable only the return waveform for a "
            "Bluetooth timing test. Python analysis remains active."
        )

        self.tft_stream_checkbox.toggled.connect(  # Apply changes to the TFT stream without stopping the laptop graph
            self.set_tft_stream
        )


        self.demo_sms = QCheckBox(  # Let the user explicitly allow SMS alerts during a simulation
            "Enable real SMS for simulations (TEST)"
        )

        self.demo_sms.toggled.connect(  # Update the Arduino when the simulation SMS setting changes
            self.demo_sms_changed
        )

        self.demo_sms.setToolTip(
            "Off by default. Test messages are labelled "
            "as simulations."
        )


        self.sim_buttons = []  # Keep references to the preset simulation buttons

        for title, bpm, mode in [  # Each preset pairs a button title with a BPM value and a pattern number

            ("Normal · 75", 75, 1),
            ("High · 120", 120, 2),
            ("Low · 50", 50, 3),
            ("Premature beats", 75, 4),
            ("Irregular", 75, 5)

        ]:

            btn = QPushButton(title)

            btn.clicked.connect(
                lambda checked=False, b=bpm, m=mode:  # Remember the rate and pattern assigned to this button
                self.start_simulation(b, m)
            )

            self.sim_buttons.append(btn)

        custom = QPushButton("Custom BPM")

        custom.clicked.connect(  # Ask the user for a custom simulated heart rate
            self.custom_simulation
        )

        stop = QPushButton("Stop simulation")

        stop.clicked.connect(  # Return to live input when the simulation stops
            self.stop_simulation
        )

        self.sim_buttons.extend([custom, stop])


        central = QWidget()

        self.setCentralWidget(central)

        self.setStyleSheet("""

            QMainWindow,QWidget {

                background:#0a111a;
                color:#e4edf5;
                font-size:13px;

            }

            QFrame#panel {

                background:#131f2c;
                border:1px solid #314151;
                border-radius:8px;

            }

            QLabel {

                background:transparent;
                padding:2px;

            }

            QPushButton,QComboBox {

                background:#233448;
                border:1px solid #40566b;
                border-radius:5px;
                padding:7px;
                color:#e4edf5;

            }

            QPushButton:hover {

                background:#354b61;

            }

            QPushButton:disabled {

                color:#758495;

            }

            QCheckBox {

                spacing:6px;

            }

        """)  # Set the colours, fonts and appearance of the dashboard controls


        main_layout = QVBoxLayout(central)

        main_layout.setContentsMargins(
            12, 10, 12, 10
        )

        header = QHBoxLayout()

        title = QLabel(
            "CARDIOGUARD  |  ECG RHYTHM MONITOR"
        )

        title.setStyleSheet(
            "font-size:19px;font-weight:bold;"
        )

        for widget in (
            title,
            self.source_label,
            self.bt_label,
            self.indicator
        ):

            header.addWidget(widget)

            if widget is title:

                header.addStretch()

        main_layout.addLayout(header)

        self.panels = []

        def panel(widgets):  # Place related controls together in a dashboard panel

            frame = QFrame()

            frame.setObjectName("panel")

            layout = QVBoxLayout(frame)

            layout.setContentsMargins(
                10, 6, 10, 6
            )

            for w in widgets:

                layout.addWidget(w)

            self.panels.append(frame)

            return frame, layout

        stats = QHBoxLayout()

        for widgets in (

            [self.bpm_label],

            [
                self.condition_label,
                self.rhythm_label
            ],

            [
                self.electrode_label,
                self.quality_label
            ]

        ):

            f, _ = panel(widgets)

            stats.addWidget(f, 1)

        self.bpm_label.setStyleSheet(
            "font-size:31px;font-weight:bold;"
        )

        main_layout.addLayout(stats)


        self.graph_stack = QStackedWidget()  # Switch between live and saved graphs in the same area

        self.graph_stack.addWidget(self.graph)

        playback = QWidget()

        play_layout = QVBoxLayout(playback)

        self.play_label = QLabel(
            "RECORDED ECG"
        )

        self.play_label.setWordWrap(True)

        self.play_graph = pg.PlotWidget(  # Use a separate graph for recorded data
            background="#0a111a"
        )

        self.play_graph.showGrid(
            x=True,
            y=True,
            alpha=0.22
        )

        self.play_graph.setLabel(
            "bottom",
            "Session time (s)"
        )

        self.play_graph.setLabel(
            "left",
            "Filtered ADC units"
        )

        self.play_curve = self.play_graph.plot(
            pen=pg.mkPen("#71baff", width=1.5),
            connect="finite"
        )

        self.play_slider = QSlider(
            Qt.Orientation.Horizontal
        )

        self.play_slider.valueChanged.connect(  # Move the saved waveform to the selected playback time
            self.render_playback
        )

        self.play_button = QPushButton(
            "Play / pause"
        )

        self.play_button.clicked.connect(  # Start or pause playback
            self.toggle_playback
        )

        back = QPushButton(
            "Return to live ECG"
        )

        back.clicked.connect(  # Return from the saved recording to the live display
            self.return_live
        )

        self.export_wave_button = QPushButton(
            "Save waveform PNG"
        )

        self.export_wave_button.clicked.connect(  # Export an image of the recorded waveform
            self.save_playback_png
        )

        controls = QHBoxLayout()

        controls.addWidget(self.play_button)
        controls.addWidget(self.export_wave_button)
        controls.addWidget(back)

        play_layout.addWidget(self.play_label)
        play_layout.addWidget(self.play_graph, 1)
        play_layout.addWidget(self.play_slider)
        play_layout.addLayout(controls)

        self.graph_stack.addWidget(playback)

        main_layout.addWidget(
            self.graph_stack,
            1
        )


        details = QHBoxLayout()

        f, _ = panel([
            self.warning_label,
            self.advice_label,
            self.sms_label
        ])

        details.addWidget(f, 1)

        f, l = panel([self.rec_label])

        details.addWidget(f, 1)

        r = QHBoxLayout()

        r.addWidget(self.record_button)
        r.addWidget(self.snapshot_button)

        l.addLayout(r)

        r = QHBoxLayout()

        r.addWidget(self.history_combo, 1)
        r.addWidget(self.history_button)
        r.addWidget(self.delete_record_button)

        l.addLayout(r)

        l.addWidget(self.tft_stream_checkbox)

        main_layout.addLayout(details)


        f, l = panel([

            QLabel(
                "ECG SIMULATIONS  •  synthetic input "
                "to the existing detector"
            )

        ])

        grid = QGridLayout()

        for i, btn in enumerate(self.sim_buttons):

            grid.addWidget(btn, i // 4, i % 4)

        l.addLayout(grid)

        l.addWidget(self.demo_sms)

        main_layout.addWidget(f)

        row = QHBoxLayout()

        row.addWidget(self.pause_button)
        row.addWidget(self.reset_button)

        row.addStretch()

        row.addWidget(
            QLabel("250 Hz input | 5-second display")
        )

        main_layout.addLayout(row)


        self.paused = False  # Start with analysis running

        self.simulation_active = False  # Use the real sensor until a simulation is selected
        self.simulation_bpm = None
        self.simulation_mode = 0

        self.sim_next = 0.0  # Schedule simulated samples using the same timing as the sensor
        self.sim_index = 0

        self.last_ui_sent = 0.0  # Remember the last status update sent to the Arduino
        self.last_valid_sample = 0.0
        self.last_peak_time = 0.0

        self.was_stale = False

        self.last_gap_notice = float("-inf")

        self.theme_key = None


        self.rec_dir = (  # Choose the folder that holds ECG sessions
            Path(__file__).resolve().parent
            / "recordings"
        )

        self.rec_dir.mkdir(exist_ok=True)

        self.rec_file = None  # No recording file is open at startup
        self.rec_writer = None
        self.rec_meta = None

        self.rec_start = 0.0
        self.rec_last_t = -1.0 / FS

        self.rec_gap_pending = True  # Treat the first recorded point as the start of a new segment

        self.history_index = 0
        self.history_paths = []

        self.play_rows = None
        self.play_path = None

        self.play_timer = QTimer(self)  # Advance playback independently of incoming live readings

        self.play_timer.setInterval(100)

        self.play_timer.timeout.connect(
            self.advance_playback
        )

        self.refresh_history()


        self.current_quality = "CHECKING"  # Check signal quality before displaying a heart rate

        self.good_quality_start = None

        self.last_quality_check = 0

        self.contact_flags = []  # Keep the recent lead status flags for contact detection

        self.contact_lost = False


        self.last_bpm_update = 0

        self.last_filtered_send = 0

        self.displayed_bpm = None

        self.last_calculated_bpm = None

        self.pending_bpm = None  # Hold a sudden BPM change until further estimates confirm it

        self.pending_bpm_count = 0

        self.bpm_history = []  # Keep recent heart rate estimates for averaging

        self.premature_streak = 0  # Count consecutive checks that identify a short interval

        self.last_beep_peak_sample = None  # Remember the last peak considered for a buzzer command

        self.last_beep_wall = float("-inf")


        self.rx_queue = queue.Queue(
            maxsize=2500  # Allow up to ten seconds of incoming samples at 250 Hz
        )

        self.ble = BLEWorker(self.rx_queue)  # Connect the Bluetooth worker to the dashboard queue

        self.diag_last = time.monotonic()  # Start timing the once-per-second diagnostic report
        self.diag_counts = (0, 0, 0)
        self.diag_line = ""
        self.gap_reason = "startup"
        self.ble.start()  # Start receiving data in the background


        self.timer = QTimer()

        self.timer.timeout.connect(
            self.update_gui
        )

        self.timer.start(20)  # Request a screen update every 20 milliseconds


    def filter_sample(self, raw_value):  # Clean one ECG sample while retaining the previous filter states

        centered = float(raw_value) - 512.0  # Subtract the midpoint of the Arduino's 10-bit input range
        if self.sample_count == 1:
            self.hp_state = sosfilt_zi(self.sos_hp) * centered  # Start near the first sample level to reduce the initial filter transient

        hp_output, self.hp_state = sosfilt(  # Remove slow baseline movement first
            self.sos_hp,
            [centered],
            zi=self.hp_state
        )

        lp_output, self.lp_state = sosfilt(  # Reduce rapid high-frequency changes next
            self.sos_lp,
            hp_output,
            zi=self.lp_state
        )

        notch_output, self.notch_state = lfilter(  # Reduce the remaining 50 Hz mains interference
            self.notch_b,
            self.notch_a,
            lp_output,
            zi=self.notch_state
        )

        value = float(notch_output[0])

        self.sg_buffer.append(value)  # Add the new value to the smoothing window

        if len(self.sg_buffer) > self.sg_window:

            self.sg_buffer.pop(0)

        if len(self.sg_buffer) == self.sg_window:  # Apply smoothing only once all 15 values are available

            value = float(
                np.dot(
                    self.sg_coefficients,
                    np.array(
                        self.sg_buffer,
                        dtype=float
                    )
                )
            )

        return value


    def update_ecg_graph(self):  # Draw both sides of the sweep with a gap at the current position

        if self.sweep_index <= 0:

            left_end = 0

            right_start = 1

        else:

            left_end = self.sweep_index

            right_start = self.sweep_index + 1

        if left_end > 1:

            self.curve_left.setData(
                self.sweep_x[:left_end],
                self.sweep_values[:left_end],
                connect="finite"  # Leave gaps wherever the waveform contains missing values
            )

        else:

            self.curve_left.clear()

        if right_start < self.sweep_samples:

            self.curve_right.setData(
                self.sweep_x[right_start:],
                self.sweep_values[right_start:],
                connect="finite"
            )

        else:

            self.curve_right.clear()


    def update_gui(self):  # Process incoming data and refresh the display on each timer tick

        now = time.monotonic()

        self.handle_device_events()  # Apply commands received from the physical buttons and joystick

        for _ in range(250):  # Process up to one second of queued readings per screen update

            try:

                adc, lp, lm = (
                    self.rx_queue.get_nowait()
                )

            except queue.Empty:

                break

            if self.paused or self.simulation_active:  # Ignore live samples during a pause or a simulation

                continue

            if adc is None:  # A missing value marks a break in the sample stream

                self.handle_stream_gap(self.ble.last_reason)  # Keep a missing packet separate from a loose electrode

                continue

            self.last_valid_sample = now

            self.process_sample(adc, lp, lm)

        if self.simulation_active and not self.paused:  # Generate test readings only while the simulation is running

            if now - self.sim_next > 0.5:  # Avoid replaying a long backlog of simulated beats

                self.mark_gap()

                self.sim_next = now

            for _ in range(125):

                if self.sim_next > now:

                    break

                self.process_sample(
                    self.synthetic_sample(),
                    False,
                    False
                )

                self.sim_next += 1.0 / FS  # Schedule the next simulated reading four milliseconds later


        stale = (  # Check whether the live sensor stream has stopped
            not self.simulation_active
            and (
                not self.ble.connected
                or not self.ble.last_rx
                or now - self.ble.last_rx > 2.0  # Treat two seconds without a valid frame as a stale signal
            )
        )

        if stale and not self.was_stale:

            self.handle_stream_gap("no data")

        self.was_stale = stale

        if (
            not self.paused
            and self.graph_stack.currentIndex() == 0
        ):

            self.update_ecg_graph()

        if now - self.last_ui_sent >= 1.0:  # Send the dashboard state to the Arduino once per second

            self.last_ui_sent = now

            self.send_ui_state()

            if not self.paused and not stale:

                if self.simulation_active:

                    self.send_simulation_reading()

            if self.rec_file:

                try:

                    self.rec_file.flush()

                except OSError as e:

                    self.abort_recording(e)

        if now - self.diag_last >= 1.0:  # Update the data rate and lead diagnostics once per second
            elapsed = now - self.diag_last
            b = self.ble
            counts = (b.decoded_sample_count, b.lead_p, b.lead_m)
            n, plus, minus = (x-y for x,y in zip(counts, self.diag_counts))  # Subtract previous totals to count only the latest interval
            self.diag_counts = counts
            self.diag_last = now
            self.diag_line = (f"{n/elapsed:.0f} samples/s | LO+ {plus} LO- {minus} of {n} | "
                              f"gaps {b.gaps} | beeps sent/ack {b.beep_sent}/{b.beep_ack}")
            print("[ECG]", self.diag_line, "buffer", self.sample_count, "quality",  # Print sample rate, contact, gaps and buzzer information to the console
                  self.current_quality, "last gap", self.gap_reason, "queue", self.rx_queue.qsize())
            self.bt_label.setToolTip(self.diag_line)  # Show the same diagnostic summary when hovering over Bluetooth status
        self.update_dashboard(stale)


    def process_sample(  # Process a live or simulated reading through the same analysis path
        self,
        raw_value,
        lo_plus,
        lo_minus
    ):


        self.contact_flags.append(  # Flag the sample if either electrode reports lost contact
            bool(lo_plus or lo_minus)
        )

        self.contact_flags = (  # Retain only the latest contact window
            self.contact_flags[-CONTACT_WINDOW:]
        )

        flagged = sum(self.contact_flags)  # Count flagged samples rather than reacting to a single loose reading

        if flagged >= CONTACT_DISCONNECT_THRESHOLD:  # Confirm contact loss before clearing the current measurements

            if not self.contact_lost:

                history = self.contact_flags

                self.reset_data(
                    notify=False,
                    preserve_plot=True  # Keep earlier waveform points visible across the interruption
                )

                self.contact_flags = history
                self.gap_reason = "lead-off"

                self.mark_gap()

                self.ble.send_text("INVALID\n")

                self.current_quality = "BAD"

                self.quality_label.setText(
                    "SIGNAL QUALITY: BAD"
                )

                self.warning_label.setText(
                    "WARNING: RHYTHM ANALYSIS PAUSED"
                )

                self.send_ui_state()

            self.contact_lost = True

        elif flagged <= CONTACT_RECONNECT_THRESHOLD:  # Require the lower threshold before accepting contact again
            if self.contact_lost:
                self.current_quality = "CHECKING"
                self.quality_label.setText("SIGNAL QUALITY: CHECKING...")
            self.contact_lost = False


        if self.simulation_active:

            electrode_text = "ELECTRODES: SIMULATED"

        elif self.contact_lost:

            electrode_text = "ELECTRODES: DISCONNECTED"

        elif len(self.contact_flags) < CONTACT_WINDOW:  # Show that contact is still being checked during the first window
            electrode_text = "ELECTRODES: ACQUIRING"
        else:
            electrode_text = "ELECTRODES: CONNECTED"

        if self.electrode_label.text() != electrode_text:

            self.electrode_label.setText(
                electrode_text
            )


        if self.contact_lost:  # Leave a gap in the graph while contact is lost

            self.sweep_values[
                self.sweep_index
            ] = np.nan

            self.sweep_index = (
                self.sweep_index + 1
            ) % self.sweep_samples

            return


        timestamp = self.sample_count / FS  # Convert the sample position into seconds

        self.sample_count += 1

        self.raw_buffer.append(
            float(raw_value)
        )

        max_samples = FS * 20  # Limit the analysis history to the latest 20 seconds

        if len(self.raw_buffer) > max_samples:

            self.raw_buffer = (
                self.raw_buffer[-max_samples:]
            )

        self.time_buffer.append(timestamp)

        if len(self.time_buffer) > max_samples:

            self.time_buffer = (
                self.time_buffer[-max_samples:]
            )

        current_filtered = self.filter_sample(  # Pass the new reading through the filters
            raw_value
        )

        self.filtered_buffer.append(
            current_filtered
        )

        if len(self.filtered_buffer) > max_samples:

            self.filtered_buffer = (
                self.filtered_buffer[-max_samples:]
            )

        self.sweep_values[
            self.sweep_index
        ] = current_filtered

        self.sweep_index += 1

        if self.sweep_index >= self.sweep_samples:

            self.sweep_index = 0  # Restart the graph at the left edge

        now = time.monotonic()


        if (
            now - self.last_quality_check
            >= QUALITY_CHECK_INTERVAL
        ):

            self.last_quality_check = now

            self.check_signal_quality(
                lo_plus,
                lo_minus
            )


        if self.current_quality == "GOOD":  # Only analyse beats while the signal passes the quality checks

            if self.sample_count % 3 == 0:  # Check for beats every third sample, about every 12 milliseconds
                self.analyze_rhythm()

            if (
                self.displayed_bpm is not None
                and self.last_peak_time
                and now - self.last_peak_time > 3.0
            ):

                self.displayed_bpm = None

                self.bpm_history.clear()

                self.bpm_label.setText("BPM: --")

                self.condition_label.setText(
                    "CONDITION: --"
                )

                self.rhythm_label.setText(
                    "RHYTHM: --"
                )

                self.warning_label.setText(
                    "WARNING: NO RECENT DETECTED PEAK"
                )

                self.ble.send_text("INVALID\n")

        else:

            self.warning_label.setText(
                "WARNING: RHYTHM ANALYSIS PAUSED"
            )

            if self.displayed_bpm is not None:

                self.displayed_bpm = None

                self.bpm_history.clear()

                self.bpm_label.setText("BPM: --")

                self.condition_label.setText(
                    "CONDITION: --"
                )

                self.rhythm_label.setText(
                    "RHYTHM: --"
                )

                self.ble.send_text("INVALID\n")


        if self.sample_count % (  # Send every fifth filtered sample to the TFT at the current settings
            FS // FILTERED_SEND_HZ
        ) == 0:

            self.ble.send_filtered(
                int(current_filtered * 20)
            )


        try:

            self.record_sample(  # Record the filtered value and both lead signals together
                current_filtered,
                lo_plus,
                lo_minus
            )

        except OSError as e:

            self.abort_recording(e)


    def check_signal_quality(  # Assess signal quality before trusting the peak detector
        self,
        lo_plus,
        lo_minus
    ):

        if self.contact_lost:

            self.current_quality = "BAD"

            self.good_quality_start = None

            self.quality_label.setText(
                "SIGNAL QUALITY: BAD"
            )

            return

        window_size = int(
            QUALITY_WINDOW_SECONDS * FS
        )

        if len(self.raw_buffer) < window_size:  # Wait until two seconds of raw data have arrived

            return

        segment = np.array(
            self.raw_buffer[-window_size:],
            dtype=float
        )

        signal_range = (
            np.max(segment)
            - np.min(segment)
        )

        if signal_range < 3:  # Reject an almost flat signal

            self.current_quality = "BAD"

            self.good_quality_start = None

            self.quality_label.setText(
                "SIGNAL QUALITY: BAD"
            )

            return

        baseline = np.std(segment)  # Measure the spread of the raw ECG readings

        if baseline <= 0:

            self.current_quality = "BAD"

            self.good_quality_start = None

            self.quality_label.setText(
                "SIGNAL QUALITY: BAD"
            )

            return

        diff_signal = np.diff(segment)  # Compare each sample with its neighbour to measure rapid changes

        noise = np.std(diff_signal)

        noise_ratio = noise / max(  # Divide the spread of those changes by the overall signal spread
            baseline,
            1e-6
        )

        baseline_ratio = np.ptp(segment) / max(  # Both quantities measure the peak-to-peak range of the same segment
            signal_range,
            1e-6
        )

        good = (
            noise_ratio < NOISE_RATIO_LIMIT
            and baseline_ratio > 0  # Require a positive ratio here, the separate baseline limit is unused
        )

        current_time = time.monotonic()

        if good:

            if self.good_quality_start is None:

                self.good_quality_start = current_time  # Start timing a continuous period of good readings

            elapsed = (
                current_time
                - self.good_quality_start
            )

            if elapsed >= QUALITY_CONFIRM_SECONDS:  # Accept the signal after it stays good for two seconds

                self.current_quality = "GOOD"

        else:

            self.current_quality = "BAD"

            self.good_quality_start = None

        self.quality_label.setText(
            "SIGNAL QUALITY: "
            + self.current_quality
        )


    def analyze_rhythm(self):  # Estimate heart rate and rhythm from the spacing of detected peaks

        required = int(
            PEAK_BUFFER_SECONDS * FS
        )

        if len(self.filtered_buffer) < required:  # Wait for enough filtered samples to fill the peak detection window

            return

        signal = np.array(
            self.filtered_buffer[-required:],
            dtype=float
        )

        centered = signal - np.median(signal)  # Subtract the median so the waveform is centred near zero

        squared = centered ** 2  # Emphasise large peaks of either polarity

        mean_value = np.mean(squared)

        std_value = np.std(squared)

        threshold = mean_value + 0.8 * std_value  # Adjust the detection threshold to the current signal

        peaks, properties = find_peaks(  # Find possible R peaks above the threshold
            squared,
            height=threshold,
            distance=int(MIN_RR * FS)  # Require at least 75 samples between peaks at 250 Hz
        )


        if len(peaks) > 0:

            peak_base_sample = (  # Locate the start of this window in the full sample stream
                self.sample_count - len(signal)
            )

            latest_peak_sample = (  # Convert the newest peak position to an absolute sample number
                peak_base_sample + int(peaks[-1])
            )

            if (
                self.last_beep_peak_sample is None
                or latest_peak_sample
                > self.last_beep_peak_sample
            ):

                now_peak = time.monotonic()

                spaced = (  # Avoid counting a nearby peak twice

                    self.last_beep_peak_sample is None

                    or latest_peak_sample
                    - self.last_beep_peak_sample
                    >= int(MIN_RR * FS)

                )

                fresh = (  # Only beep for a recent peak

                    self.sample_count
                    - 1
                    - latest_peak_sample

                    <= int(0.10 * FS)

                )

                timely = (

                    now_peak - self.sim_next < 0.12

                    if self.simulation_active

                    else (

                        self.rx_queue.qsize() <= 30  # Avoid delayed beeps when many samples are still waiting

                        and now_peak
                        - self.ble.last_rx < 0.25

                    )

                )

                if (
                    self.ble.connected
                    and spaced
                    and fresh
                    and timely
                    and now_peak - self.last_beep_wall >= 0.24  # Leave at least 240 milliseconds between buzzer commands
                ):

                    print(  # Log the sample number of the peak that triggered the beep
                        "SENDING BEEP COMMAND:",
                        latest_peak_sample
                    )

                    self.ble.send_text("BEEP\n")

                    self.last_beep_wall = now_peak

                self.last_beep_peak_sample = (
                    latest_peak_sample
                )

                self.last_peak_time = time.monotonic()

        if len(peaks) < 2:  # At least two peaks are needed to measure one interval

            return


        rr = np.diff(peaks) / FS  # Convert distances between successive R peaks into seconds

        rr = rr[  # Keep only intervals within the configured limits
            (rr >= MIN_RR)
            & (rr <= MAX_RR)
        ]

        if len(rr) == 0:

            return

        calculation_samples = int(
            BPM_CALCULATION_SECONDS * FS
        )

        calculation_start = (
            required - calculation_samples
        )

        recent_peaks = peaks[  # Select peaks in the four-second heart rate window
            peaks >= calculation_start
        ]

        if len(recent_peaks) >= 2:

            recent_rr = (
                np.diff(recent_peaks) / FS
            )

            recent_rr = recent_rr[
                (recent_rr >= MIN_RR)
                & (recent_rr <= MAX_RR)
            ]

        else:

            recent_rr = rr  # Fall back to the longer window if too few recent peaks are available

        if len(recent_rr) == 0:

            return

        mean_rr = np.mean(recent_rr)  # Find the average time between accepted heartbeats

        calculated_bpm = 60.0 / mean_rr  # Divide 60 seconds by seconds per beat to get beats per minute

        if not np.isfinite(calculated_bpm):  # Ignore an invalid numerical result

            return


        self.bpm_history.append(calculated_bpm)

        if len(self.bpm_history) > 5:

            self.bpm_history = self.bpm_history[-5:]  # Retain the five latest estimates for averaging

        now = time.monotonic()

        if (
            now - self.last_bpm_update
            < BPM_DISPLAY_INTERVAL
        ):

            return

        self.last_bpm_update = now

        average_bpm = np.mean(
            self.bpm_history[-3:]
        )


        if self.displayed_bpm is None:  # Display the first available estimate without comparing it to an old one

            self.displayed_bpm = average_bpm

            self.last_calculated_bpm = average_bpm

            self.pending_bpm = None

            self.pending_bpm_count = 0

            self.update_bpm_display()

        else:

            difference = abs(
                average_bpm - self.displayed_bpm
            )

            if difference >= RAPID_BPM_CHANGE:  # Check sudden changes before replacing the displayed rate

                if (
                    self.pending_bpm is not None
                    and abs(
                        average_bpm - self.pending_bpm
                    ) < RAPID_BPM_CHANGE
                ):

                    self.pending_bpm_count += 1

                else:

                    self.pending_bpm = average_bpm

                    self.pending_bpm_count = 1

                self.bpm_label.setText(
                    f"BPM: {self.displayed_bpm:.0f} "
                    "(STABILIZING...)"
                )

                if (
                    self.pending_bpm_count
                    >= BPM_STABILITY_COUNT
                ):

                    self.displayed_bpm = self.pending_bpm  # Accept the new rate after similar estimates confirm it

                    self.pending_bpm = None

                    self.pending_bpm_count = 0

                    self.update_bpm_display()

            else:

                self.pending_bpm = None

                self.pending_bpm_count = 0

                self.displayed_bpm = (
                    0.7 * self.displayed_bpm  # Give the previous displayed rate 70% of the weight
                    + 0.3 * average_bpm  # Give the latest average the remaining 30%
                )

                self.update_bpm_display()

        self.last_calculated_bpm = average_bpm


        if len(rr) >= 2:

            rr_mean = np.mean(rr)

            rr_std = np.std(rr)

            variation = rr_std / max(  # Compare the spread of beat intervals with their mean
                rr_mean,
                1e-6
            )

            if variation > RR_VARIATION_LIMIT:  # Flag an irregular pattern when this ratio exceeds the limit

                self.rhythm_label.setText(
                    "RHYTHM: IRREGULAR RHYTHM PATTERN"
                )

            else:

                self.rhythm_label.setText(
                    "RHYTHM: REGULAR RHYTHM"
                )


        if len(rr) >= 2:

            latest_rr = rr[-1]

            previous_rr = rr[:-1]

            median_rr = np.median(previous_rr)  # Use the median of earlier intervals as the usual beat spacing

            if latest_rr < median_rr * PREMATURE_RATIO:  # Check whether the latest interval is unusually short

                self.premature_streak += 1  # Count qualifying analysis checks, which can revisit the same beat

            else:

                self.premature_streak = 0

            if (
                self.premature_streak
                >= PREMATURE_CONFIRMATION_COUNT
            ):

                self.warning_label.setText(
                    "WARNING: POSSIBLE PREMATURE BEATS"
                )

            else:

                self.warning_label.setText(
                    "WARNING: NO PREMATURE-BEAT WARNING"
                )

            premature_count = np.sum(  # Count short intervals across the current window
                rr < median_rr * PREMATURE_RATIO
            )

            premature_ratio = (  # Calculate the fraction of intervals classified as short
                premature_count / len(rr)
            )

            if (
                self.premature_streak >= 5  # Require a streak as well as a high fraction of short intervals
                and premature_ratio
                >= FREQUENT_PREMATURE_RATIO
            ):

                self.warning_label.setText(
                    "WARNING: FREQUENT PREMATURE BEAT PATTERN"
                )

        if not self.simulation_active:  # Send live results separately from simulation messages

            self.send_summary()


    def update_bpm_display(self):  # Update the heart rate and its range label

        if self.displayed_bpm is None:

            return

        bpm = self.displayed_bpm

        self.bpm_label.setText(
            f"BPM: {bpm:.0f}"
        )

        if bpm < 60:

            condition = "BELOW NORMAL RANGE"

        elif bpm <= 100:

            condition = "NORMAL RANGE"

        else:

            condition = "ABOVE NORMAL RANGE"

        friendly = {

            "BELOW NORMAL RANGE":
                "Possible bradycardia",

            "ABOVE NORMAL RANGE":
                "Possible tachycardia",

            "NORMAL RANGE":
                "Normal rate"

        }[condition]

        self.condition_label.setText(
            "CONDITION: " + friendly
        )


    def send_summary(self):  # Prepare the live BPM, condition, rhythm and warning for the Arduino

        if self.simulation_active:

            return

        if (
            self.displayed_bpm is None
            or self.current_quality != "GOOD"
            or self.paused
        ):

            return

        bpm = int(round(self.displayed_bpm))

        if bpm < 60:

            condition = "BELOW NORMAL RANGE"

        elif bpm <= 100:

            condition = "NORMAL RANGE"

        else:

            condition = "ABOVE NORMAL RANGE"

        rhythm = self.rhythm_label.text().replace(
            "RHYTHM: ",
            ""
        )

        warning = self.warning_label.text().replace(
            "WARNING: ",
            ""
        )

        message = (
            f"DATA,{bpm},{condition},"
            f"{rhythm},{warning}\n"
        )

        self.send_ui_state()

        self.ble.send_text(message)  # Send the completed text message over Bluetooth


    def start_simulation(self, bpm, mode=6):  # Switch from live readings to a test waveform

        if self.rec_file:

            self.mark_gap()

        self.simulation_active = True

        self.simulation_mode = mode

        self.simulation_bpm = bpm

        self.sim_index = 0

        self.sim_next = time.monotonic()

        self.paused = False

        self.pause_button.setText(
            "Pause analysis"
        )

        self.return_live()

        self.reset_data(notify=False)

        self.ble.send_text("INVALID\n")  # Clear the previous result on the TFT before showing test data

        self.send_ui_state()

    def custom_simulation(self):  # Ask for a test rate in beats per minute

        bpm, accepted = QInputDialog.getInt(
            self,
            "Custom BPM Simulation",
            "Enter simulated BPM (detector range):",
            75,
            30,
            200,
            1
        )

        if accepted:

            self.start_simulation(bpm, 6)


    def synthetic_sample(self):  # Generate one artificial waveform point at the selected rate

        base = 60.0 / self.simulation_bpm  # Convert the requested BPM into seconds per beat

        if self.simulation_mode == 4:  # Simulate an early beat followed by a longer pause

            intervals = [
                base,
                base * 0.55,
                base * 1.45,
                base
            ]

        elif self.simulation_mode == 5:  # Vary successive intervals to simulate uneven spacing

            intervals = [
                base * 0.65,
                base * 1.35,
                base * 0.8,
                base * 1.2
            ]

        else:

            intervals = [base]  # Use equal beat intervals for regular test rhythms

        t = self.sim_index / FS

        self.sim_index += 1

        phase = t % sum(intervals)  # Find the current time within the repeating beat pattern

        i = 0

        while (
            i < len(intervals) - 1
            and phase >= intervals[i]
        ):

            phase -= intervals[i]

            i += 1

        r = min(
            0.16,
            intervals[i] * 0.34
        )

        def gauss(center, width, amp):  # Build a rounded wave using its centre, width and height

            return amp * np.exp(
                -0.5 * (
                    (phase - center) / width
                ) ** 2
            )

        v = (
            gauss(r - 0.09, 0.022, 20)  # Small P wave before the main peak
            + gauss(r - 0.025, 0.009, -30)  # Downward Q wave
            + gauss(r, 0.013, 230)  # Tall R wave used for peak detection
            + gauss(r + 0.027, 0.013, -53)  # Downward S wave after the peak
            + gauss(  # Broader T wave later in the cycle
                r + min(
                    0.18,
                    intervals[i] * 0.36
                ),
                0.045,
                40
            )
        )

        return int(
            np.clip(512 + v, 0, 1023)
        )


    def send_simulation_reading(self):  # Send simulated results using a separate message type

        if (
            not self.simulation_active
            or self.paused
            or self.displayed_bpm is None
        ):

            return

        if self.current_quality != "GOOD":  # Skip simulated SMS and data updates until quality is good

            return

        bpm = int(round(self.displayed_bpm))

        rhythm = int(
            "IRREGULAR"
            in self.rhythm_label.text()
        )

        warning = (  # Encode the warning level for the Arduino

            2

            if "FREQUENT"
            in self.warning_label.text()

            else int(
                "POSSIBLE PREMATURE"
                in self.warning_label.text()
            )

        )

        self.ble.send_text(
            f"SIM,{bpm},{rhythm},{warning},"
            f"{int(self.demo_sms.isChecked())}\n"  # Include 1 only when simulation SMS is explicitly enabled
        )

    def demo_sms_changed(self, checked):  # Apply changes to the simulation SMS checkbox

        if (
            hasattr(self, "ble")
            and self.simulation_active
        ):

            self.send_simulation_reading()


    def stop_simulation(self):  # Stop the test waveform and return to the sensor

        if not self.simulation_active:

            return

        self.mark_gap()

        self.simulation_active = False

        self.simulation_mode = 0

        self.simulation_bpm = None

        self.demo_sms.setChecked(False)  # Switch off permission for test messages when leaving simulation

        self.reset_data(notify=False)

        self.ble.send_text("INVALID\n")

        self.send_ui_state()


    def toggle_pause(self):  # Pause or resume analysis from the dashboard or physical button

        self.paused = not self.paused

        self.mark_gap()

        self.reset_data(notify=False)

        self.sim_next = time.monotonic()

        self.pause_button.setText(
            "Resume analysis"
            if self.paused
            else "Pause analysis"
        )

        self.ble.send_text("INVALID\n")

        self.send_ui_state()


    def reset_data(  # Clear analysis history so separate signal segments are not mixed
        self,
        notify=True,
        preserve_plot=False
    ):

        if notify:

            self.mark_gap()

        self.last_bpm_update = 0

        self.last_quality_check = 0

        self.contact_flags = []

        self.contact_lost = False

        self.last_peak_time = 0.0

        if hasattr(self, "ble"):

            self.ble.filtered_pending.clear()

        self.raw_buffer.clear()

        self.filtered_buffer.clear()

        self.time_buffer.clear()

        if preserve_plot:

            self.sweep_values[
                self.sweep_index
            ] = np.nan

            self.sweep_index = (
                self.sweep_index + 1
            ) % self.sweep_samples

        else:

            self.sweep_values[:] = np.nan

            self.sweep_index = 0

        self.sg_buffer.clear()

        self.sample_count = 0  # Restart sample timing for the new segment

        self.displayed_bpm = None

        self.last_calculated_bpm = None

        self.pending_bpm = None

        self.pending_bpm_count = 0

        self.bpm_history.clear()

        self.premature_streak = 0

        self.last_beep_peak_sample = None

        self.last_beep_wall = float("-inf")

        self.good_quality_start = None

        self.current_quality = "CHECKING"

        self.hp_state = np.zeros(  # Clear filter memory left over from the previous signal
            (self.sos_hp.shape[0], 2)
        )

        self.lp_state = np.zeros(
            (self.sos_lp.shape[0], 2)
        )

        self.notch_state = lfilter_zi(
            self.notch_b,
            self.notch_a
        ) * 0

        self.bpm_label.setText("BPM: --")

        self.condition_label.setText(
            "CONDITION: --"
        )

        self.rhythm_label.setText(
            "RHYTHM: --"
        )

        self.warning_label.setText(
            "WARNING: --"
        )

        self.quality_label.setText(
            "SIGNAL QUALITY: CHECKING..."
        )

        self.electrode_label.setText(
            "ELECTRODES: SIMULATED"
            if self.simulation_active
            else "ELECTRODES: CHECKING..."
        )

        if not preserve_plot:

            self.curve_left.clear()

            self.curve_right.clear()

        if notify and hasattr(self, "ble"):

            self.ble.send_text("INVALID\n")

            self.send_ui_state()


    def handle_stream_gap(self, reason="gap"):  # Handle missing Bluetooth samples separately from electrode loss
        self.gap_reason = reason
        was_off = self.contact_lost

        self.mark_gap()

        self.reset_data(
            notify=False,
            preserve_plot=True
        )

        self.contact_lost = was_off  # Keep the previous contact state until new samples confirm recovery
        if was_off:
            self.contact_flags = [True] * CONTACT_WINDOW
        self.electrode_label.setText("ELECTRODES: NO DATA")
        self.quality_label.setText("SIGNAL QUALITY: STREAM GAP")
        self.warning_label.setText("WARNING: ECG STREAM INTERRUPTED")
        now = time.monotonic()

        if now - self.last_gap_notice >= 1.0:

            self.last_gap_notice = now

            self.ble.send_text("INVALID\n")

            self.send_ui_state()


    def reset_view(self, checked=False):  # Clear the visible sweep without resetting the full analysis

        self.sweep_values[:] = np.nan

        self.sweep_index = 0

        self.curve_left.clear()

        self.curve_right.clear()


    def set_tft_stream(self, enabled):  # Control whether graph points are sent to the Arduino

        self.ble.tft_stream_enabled = bool(enabled)

        self.ble.filtered_pending.clear()


    def update_dashboard(self, stale):  # Refresh labels and colours for the current connection and signal state

        if self.paused:

            key, color, bg = (
                "paused",
                "#81b8ff",
                "#17263c"
            )

        elif (
            stale
            or self.current_quality != "GOOD"
            or self.displayed_bpm is None
        ):

            key, color, bg = (
                "waiting",
                "#e4b85c",
                "#28251a"
            )

        elif (
            self.displayed_bpm < 60
            or self.displayed_bpm > 100
        ):

            key, color, bg = (
                "rate",
                "#ff636e",
                "#351a24"
            )

        elif (

            "IRREGULAR"
            in self.rhythm_label.text()

            or "FREQUENT PREMATURE"
            in self.warning_label.text()

            or "POSSIBLE PREMATURE"
            in self.warning_label.text()

        ):

            key, color, bg = (
                "rhythm",
                "#ffbd54",
                "#352918"
            )

        else:

            key, color, bg = (
                "normal",
                "#36df92",
                "#12291f"
            )

        if key != self.theme_key:

            self.theme_key = key

            for panel in self.panels:

                panel.setStyleSheet(
                    f"QFrame#panel {{"
                    f"background:{bg};"
                    f"border:1px solid {color};"
                    f"border-radius:8px;"
                    f"}}"
                )

            self.bpm_label.setStyleSheet(
                f"font-size:31px;"
                f"font-weight:bold;"
                f"color:{color};"
            )

            self.condition_label.setStyleSheet(
                f"font-size:15px;"
                f"font-weight:bold;"
                f"color:{color};"
            )

            self.curve_left.setPen(
                pg.mkPen(color, width=1.5)
            )

            self.curve_right.setPen(
                pg.mkPen(color, width=1.5)
            )

            self.graph.setBackground(bg)

            green = (
                "#36df92"
                if key == "normal"
                else "#304039"
            )

            red = (
                "#ff515e"
                if key in ("rate", "rhythm")
                else "#49282e"
            )

            self.indicator.setText(
                f'<span style="color:{green}">●</span> '
                f'<span style="color:{red}">●</span>'
            )

        mode = (
            "SIMULATION"
            if self.simulation_active
            else "LIVE ECG"
        )

        if self.paused:

            mode += " · PAUSED"

        if self.graph_stack.currentIndex() == 1:

            mode += " · live status above playback"

        self.source_label.setText(mode)

        status = self.ble.status

        if self.ble.connected:

            status = (
                "Connected / no ECG"
                if (
                    not self.ble.last_rx
                    or time.monotonic()
                    - self.ble.last_rx > 2
                )
                else "Connected"
            )

        self.bt_label.setText(
            "Bluetooth: "
            + status
            + f" | losses: {self.ble.loss_events}"
        )

        self.bt_label.setStyleSheet(
            "color:"
            + (
                "#76baff"
                if self.ble.connected
                else "#e4b85c"
            )
            + ";"
        )


        if self.paused:

            advice = (
                "Analysis paused. Resume to obtain new readings."
            )

        elif stale:

            advice = (
                "No current ECG. Check Bluetooth and electrodes."
            )

        elif (
            self.current_quality != "GOOD"
            or self.displayed_bpm is None
        ):

            advice = (
                "Waiting for usable signal. "
                "Check electrodes and minimise movement."
            )

        elif key == "rate":

            advice = (
                "High resting rate: stop activity, rest and "
                "recheck. Seek advice if persistent."
                if self.displayed_bpm > 100
                else
                "Low resting rate: rest safely and seek "
                "advice if unexpected or persistent."
            )

        elif key == "rhythm":

            advice = (
                "Possible irregular rhythm or early beats. "
                "Recheck and seek medical evaluation if recurrent."
            )

        else:

            advice = (
                "No rate or rhythm warning in the "
                "current analysis window."
            )

        if key in ("rate", "rhythm"):

            advice += (
                " Severe symptoms such as chest pain, "
                "fainting or breathlessness: seek emergency help."
            )

        if not self.paused:
            if stale:
                advice = "No incoming ECG samples. Check Bluetooth and the Uno data stream."
            elif self.contact_lost:
                advice = "Lead-off confirmed. Check pads, cable and plug."
            elif self.sample_count < FS * PEAK_BUFFER_SECONDS:
                advice = (f"Collecting ECG: {self.sample_count/FS:.1f} / {PEAK_BUFFER_SECONDS} s"
                          + (f" | Last interruption: {self.gap_reason}" if not self.simulation_active else ""))
            elif self.current_quality != "GOOD":
                advice = "ECG arriving. Signal quality has not passed the existing checks."
        self.advice_label.setText(advice)

        if self.rec_file:

            self.rec_label.setText(
                "● REC  "
                + self.format_time(
                    time.monotonic() - self.rec_start
                )
            )

        else:

            self.rec_label.setText(
                "Recording: Idle"
            )


    @staticmethod
    def format_time(seconds):  # Format elapsed time for display

        s = max(0, int(seconds))

        return (
            f"{s // 3600:02}:"
            f"{s // 60 % 60:02}:"
            f"{s % 60:02}"
        )


    def send_ui_state(self):  # Send pause, recording, quality and simulation settings to the TFT

        if not self.ble.connected:

            return

        q = {
            "CHECKING": 0,
            "GOOD": 1,
            "BAD": 2
        }.get(self.current_quality, 0)

        elapsed = (
            int(time.monotonic() - self.rec_start)
            if self.rec_file
            else 0
        )

        self.ble.send_text(
            f"UI,{int(self.paused)},"
            f"{int(bool(self.rec_file))},"
            f"{q},{self.simulation_mode},"
            f"{elapsed},{len(self.history_paths)}\n"
        )


    def handle_device_events(self):  # Translate Arduino control events into dashboard actions

        while True:

            try:

                kind, code = (
                    self.ble.control_queue.get_nowait()
                )

            except queue.Empty:

                break

            if kind == "link_lost":

                if not self.simulation_active:

                    self.handle_stream_gap("link lost")

                    self.was_stale = True

                self.demo_sms.setChecked(False)  # Revoke test SMS permission after a lost connection

                self.sms_label.setText(
                    "SMS: connection lost; result unknown"
                )

            elif kind == "link_up":

                self.ble.send_text("INVALID\n")  # Clear the old reading when the module reconnects

                self.send_ui_state()

                self.send_history()

            elif code == 1:  # The physical start/stop button toggles analysis
                print("[ECG] D0 button event from Arduino")
                self.toggle_pause()  # Apply the start/stop request to the Python analysis

            elif code == 2:  # Toggle recording from the device menu

                self.toggle_recording()

            elif code == 3:  # Reset the live graph

                self.reset_view()

            elif code in (4, 5, 6, 7, 8):  # Convert the selected preset into a rate and waveform pattern

                bpm, mode = {

                    4: (75, 1),
                    5: (120, 2),
                    6: (50, 3),
                    7: (75, 4),
                    8: (75, 5)

                }[code]

                self.start_simulation(bpm, mode)

            elif code == 9:  # Stop the running simulation

                self.stop_simulation()

            elif code == 10:  # Open the custom rate input

                self.custom_simulation()

            elif code == 11:  # Load the recording list when the history page opens

                self.refresh_history()

                self.history_index = 0

                self.send_history()

            elif code == 12:

                if self.history_paths:

                    self.history_index = (
                        self.history_index + 1
                    ) % len(self.history_paths)

                self.send_history()

            elif code == 13:

                if self.history_paths:

                    self.open_recording(
                        self.history_paths[
                            self.history_index
                        ]
                    )

            elif code == 20:  # The Arduino has started sending an SMS

                self.sms_label.setText(
                    "SMS: sending / awaiting modem"
                )

            elif code == 21:  # The network accepted the message, but delivery is unconfirmed

                self.sms_label.setText(
                    "SMS: accepted by network "
                    "(delivery not verified)"
                )

            elif code == 22:  # The modem reported a failure or timeout

                self.sms_label.setText(
                    "SMS: failed / timed out"
                )


    def mark_gap(self):  # Mark a break so playback will not join unrelated samples

        if self.rec_file:

            self.rec_gap_pending = True

    def toggle_recording(self):  # Use the current recording state to choose start or stop

        if self.rec_file:

            self.stop_recording()

        else:

            self.start_recording()


    def start_recording(self):  # Create a new recording and prepare its session information

        self.return_live()

        stem = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        path = self.rec_dir / (stem + ".csv")

        try:

            self.rec_file = path.open(
                "w",
                newline="",
                encoding="utf-8"
            )

            self.rec_writer = csv.writer(  # Write each recorded sample as one CSV row
                self.rec_file
            )

            self.rec_writer.writerow([  # Label the columns before writing measurements
                "seconds",
                "filtered",
                "bpm",
                "condition",
                "rhythm",
                "warning",
                "quality",
                "electrodes",
                "source"
            ])

            self.rec_meta = {  # Keep session information separately from individual readings

                "file": path.name,

                "created": datetime.now().isoformat(
                    timespec="seconds"
                ),

                "duration": 0,

                "samples": 0,

                "sources": [],

                "last_bpm": None,

                "loss_events_start":
                    self.ble.loss_events

            }

            self.rec_start = time.monotonic()

            self.rec_last_t = -1 / FS

            self.rec_gap_pending = True

            self.record_button.setText(
                "Stop recording"
            )

            self.send_ui_state()

        except OSError as e:

            if self.rec_file:

                self.rec_file.close()

            self.rec_file = None

            self.rec_writer = None

            QMessageBox.warning(
                self,
                "Recording error",
                str(e)
            )


    def record_sample(self, value, lp, lm):  # Save one filtered sample together with its time and lead status

        if not self.rec_file:

            return

        elapsed = (
            time.monotonic() - self.rec_start
        )

        source = (
            "SIMULATION"
            if self.simulation_active
            else "LIVE"
        )

        if self.rec_gap_pending:

            t = max(
                self.rec_last_t + 1 / FS,
                elapsed
            )

            self.rec_writer.writerow([  # Mark a break in the recorded waveform
                f"{t:.4f}",
                "nan",
                "",
                "",
                "",
                "",
                "GAP",
                "",
                source
            ])

            self.rec_last_t = t

            self.rec_gap_pending = False

        t = self.rec_last_t + 1 / FS

        self.rec_last_t = t

        bpm = (
            ""
            if (
                self.displayed_bpm is None
                or self.current_quality != "GOOD"
            )
            else int(round(self.displayed_bpm))
        )

        self.rec_writer.writerow([
            f"{t:.4f}",
            f"{value:.5f}",
            bpm,
            self.condition_label.text(),
            self.rhythm_label.text(),
            self.warning_label.text(),
            self.current_quality,
            self.electrode_label.text(),
            source
        ])

        self.rec_meta["samples"] += 1

        if source not in self.rec_meta["sources"]:

            self.rec_meta["sources"].append(source)

        if bpm != "":

            self.rec_meta["last_bpm"] = bpm


    def abort_recording(self, error):  # Stop writing and report a file error

        if self.rec_file:

            try:

                self.rec_file.close()

            except OSError:

                pass

        self.rec_file = None

        self.rec_writer = None

        self.record_button.setText(
            "Start recording"
        )

        self.send_ui_state()

        QMessageBox.warning(
            self,
            "Recording error",
            f"{error}\nPartial CSV may remain in recordings."
        )


    def stop_recording(self):  # Finish the recording and save its supporting files

        if not self.rec_file:

            return

        path = Path(self.rec_file.name)

        self.rec_meta["duration"] = max(
            time.monotonic() - self.rec_start,
            self.rec_last_t
        )

        self.rec_meta["detected_loss_events"] = (
            self.ble.loss_events
            - self.rec_meta["loss_events_start"]
        )

        try:

            self.rec_file.close()

        except OSError as e:

            self.abort_recording(e)

            return

        self.rec_file = None

        self.rec_writer = None

        self.rec_meta["preview"] = (
            path.with_suffix(".png").name
        )

        self.return_live()

        self.rec_label.setText(
            "Saved: "
            + self.format_time(
                self.rec_meta["duration"]
            )
        )

        self.record_button.setText(
            "Start recording"
        )

        self.grab().save(  # Save the dashboard appearance at the end of the session
            str(path.with_suffix(".png"))
        )

        try:

            path.with_suffix(".json").write_text(
                json.dumps(  # Store the recording details in JSON format
                    self.rec_meta,
                    indent=2
                ),
                encoding="utf-8"
            )

        except OSError as e:

            QMessageBox.warning(
                self,
                "Recording metadata error",
                str(e)
            )

        self.refresh_history()

        self.send_ui_state()

        self.send_history()


    def refresh_history(self):  # Rebuild the list of recordings available for playback

        selected = self.history_combo.currentData()

        self.history_paths = []

        self.history_combo.clear()

        for path in sorted(
            self.rec_dir.glob("*.json"),
            reverse=True
        ):

            try:

                if path.is_symlink():

                    continue

                m = json.loads(
                    path.read_text(
                        encoding="utf-8"
                    )
                )

                if (
                    m["file"] != path.with_suffix(".csv").name
                    or not path.with_suffix(".csv").is_file()
                ):

                    continue

                self.history_combo.addItem(
                    f"{m['created']} | "
                    f"{self.format_time(m['duration'])} | "
                    f"{'+'.join(m['sources']) or 'EMPTY'}",
                    str(path)
                )

                self.history_paths.append(path)

            except (
                OSError,
                ValueError,
                KeyError,
                TypeError
            ):

                continue

        if selected:

            index = self.history_combo.findData(
                selected
            )

            if index >= 0:

                self.history_combo.setCurrentIndex(index)

        self.history_index = min(
            self.history_index,
            max(
                0,
                len(self.history_paths) - 1
            )
        )

        self.delete_record_button.setEnabled(
            bool(self.history_paths)
        )


    def send_history(self):  # Send the selected recording details to the TFT

        if (
            not hasattr(self, "ble")
            or not self.ble.connected
        ):

            return

        if not self.history_paths:

            self.ble.send_text(
                "HIST,0,0,0,-1,0\n"
            )

            return

        try:

            m = json.loads(
                self.history_paths[
                    self.history_index
                ].read_text(
                    encoding="utf-8"
                )
            )

            source = (
                2
                if len(m["sources"]) > 1
                else int(
                    "SIMULATION" in m["sources"]
                )
            )

            bpm = (
                m["last_bpm"]
                if m["last_bpm"] is not None
                else -1
            )

            self.ble.send_text(
                f"HIST,{self.history_index + 1},"
                f"{len(self.history_paths)},"
                f"{int(m['duration'])},"
                f"{bpm},{source}\n"
            )

        except (OSError, ValueError, KeyError):

            pass


    def open_selected_recording(self):  # Open the session chosen in the history list

        path = self.history_combo.currentData()

        if path:

            self.open_recording(Path(path))

    def open_recording(self, path):  # Read a saved recording into the playback window

        try:

            m = json.loads(
                path.read_text(
                    encoding="utf-8"
                )
            )

            with (
                self.rec_dir / m["file"]
            ).open(
                newline="",
                encoding="utf-8"
            ) as f:

                rows = list(csv.DictReader(f))

            if not rows:

                raise ValueError(
                    "No samples in this session"
                )

            self.play_rows = rows

            self.play_path = Path(path).resolve()

            self.play_t = np.array([  # Extract the recorded time for each sample
                float(r["seconds"])
                for r in rows
            ])

            self.play_y = np.array([  # Extract waveform values for plotting
                float(r["filtered"])
                for r in rows
            ])

            self.play_duration = max(
                float(m["duration"]),
                self.play_t[-1]
            )

            self.play_timer.stop()

            self.play_slider.setRange(
                0,
                int(self.play_duration * 10)
            )

            self.play_slider.setValue(0)

            self.graph_stack.setCurrentIndex(1)

            self.render_playback(0)

        except (
            OSError,
            ValueError,
            KeyError
        ) as e:

            QMessageBox.warning(
                self,
                "Playback error",
                str(e)
            )


    def render_playback(self, position):  # Draw the saved signal at the chosen playback position

        if self.play_rows is None:

            return

        t = position / 10

        end = t + DISPLAY_SECONDS

        i = int(
            np.searchsorted(
                self.play_t,
                t
            )
        )

        j = int(
            np.searchsorted(
                self.play_t,
                end,
                side="right"
            )
        )

        self.play_curve.setData(
            self.play_t[i:j],
            self.play_y[i:j],
            connect="finite"
        )

        self.play_graph.setXRange(
            t,
            end,
            padding=0
        )

        self.play_graph.setYRange(
            -500,
            500,
            padding=0
        )

        r = self.play_rows[
            min(
                max(i, 0),
                len(self.play_rows) - 1
            )
        ]

        bpm = r["bpm"] or "--"

        color = (
            "#ff636e"
            if (
                bpm != "--"
                and (
                    int(bpm) < 60
                    or int(bpm) > 100
                )
            )
            else "#36df92"
            if bpm != "--"
            else "#e4b85c"
        )

        self.play_curve.setPen(
            pg.mkPen(color, width=1.5)
        )

        self.play_label.setText(
            f"RECORDED ECG | {r['source']} | "
            f"{self.format_time(t)} / "
            f"{self.format_time(self.play_duration)} | "
            f"BPM: {bpm}\n"
            f"{r['condition']}   "
            f"{r['rhythm']}   "
            f"{r['warning']}   "
            f"Quality: {r['quality']}"
        )

        self.play_label.setStyleSheet(
            "color:"
            + color
            + ";font-weight:bold;"
        )


    def toggle_playback(self):  # Start or pause the playback timer

        if self.play_timer.isActive():

            self.play_timer.stop()

        else:

            if (
                self.play_slider.value()
                >= self.play_slider.maximum()
            ):

                self.play_slider.setValue(0)

            self.play_timer.start()

    def advance_playback(self):  # Move the recorded graph forward on each timer tick

        v = self.play_slider.value() + 1

        self.play_slider.setValue(v)

        if v >= self.play_slider.maximum():

            self.play_timer.stop()

    def return_live(self):  # Return to the live graph without deleting the recording

        if hasattr(self, "play_timer"):

            self.play_timer.stop()

        self.graph_stack.setCurrentIndex(0)


    def save_playback_png(self):  # Export the waveform image to a chosen file

        if (
            self.play_rows is None
            or self.graph_stack.currentIndex() != 1
        ):

            QMessageBox.information(
                self,
                "Save waveform",
                "Open a saved recording first."
            )

            return

        self.play_timer.stop()

        name, _ = QFileDialog.getSaveFileName(
            self,
            "Save recorded ECG waveform",
            str(
                self.rec_dir
                / "recorded_waveform.png"
            ),
            "PNG image (*.png)"
        )

        if name:

            if not name.lower().endswith(".png"):

                name += ".png"

            success = (
                self.graph_stack
                .currentWidget()
                .grab()
                .save(name)
            )

            if not success:

                QMessageBox.warning(
                    self,
                    "Save error",
                    "Could not save the PNG."
                )


    def delete_selected_recording(self):  # Check the selected recording and request confirmation before deleting it

        selected = self.history_combo.currentData()

        if not selected:

            return

        if self.rec_file:

            QMessageBox.information(
                self,
                "Delete recording",
                "Stop the active recording first."
            )

            return

        try:

            root = self.rec_dir.resolve()

            path = Path(selected)

            if (
                path.is_symlink()
                or path.resolve().parent != root
                or path.suffix != ".json"
            ):

                raise ValueError(
                    "Invalid recording path."
                )

            path = path.resolve()

            meta = json.loads(
                path.read_text(
                    encoding="utf-8"
                )
            )

            csv_path = path.with_suffix(".csv")

            preview_path = path.with_suffix(".png")

            if meta.get("file") != csv_path.name:

                raise ValueError(
                    "Recording metadata does not "
                    "match the session."
                )

            if any(
                p.is_symlink()
                for p in (
                    csv_path,
                    preview_path
                )
            ):

                raise ValueError(
                    "Unexpected linked recording file."
                )

            answer = QMessageBox.question(

                self,

                "Delete recording",

                "Permanently delete this saved ECG, "
                "metadata and automatic PNG preview?\n\n"
                "Separately exported images are not removed.",

                QMessageBox.StandardButton.Yes
                | QMessageBox.StandardButton.No,

                QMessageBox.StandardButton.No

            )

            if answer != QMessageBox.StandardButton.Yes:

                return

            if self.play_path == path:

                self.return_live()

                self.play_rows = None

                self.play_path = None

                self.play_curve.clear()

            for file in (
                csv_path,
                preview_path,
                path
            ):

                file.unlink(missing_ok=True)  # Remove each confirmed session file if it still exists

        except (
            OSError,
            ValueError,
            KeyError,
            TypeError
        ) as exc:

            QMessageBox.warning(
                self,
                "Delete error",
                str(exc)
            )

        self.refresh_history()

        self.send_ui_state()

        self.send_history()


    def save_snapshot(self):  # Save a screenshot of the dashboard

        name, _ = QFileDialog.getSaveFileName(
            self,
            "Save dashboard",
            str(
                self.rec_dir / "dashboard.png"
            ),
            "PNG image (*.png)"
        )

        if name:

            self.grab().save(
                name
                if name.lower().endswith(".png")
                else name + ".png"
            )


    def closeEvent(self, event):  # Shut down recording and Bluetooth when the window closes

        print("Stopping CARDIOGUARD...")

        if self.rec_file:

            self.stop_recording()

        self.ble.stop()

        event.accept()



def main():  # Start the desktop application

    app = QApplication(sys.argv)  # Create the Qt application before building any windows

    window = CardioGuard()  # Build the dashboard and start its background worker

    window.show()  # Display the main window

    sys.exit(app.exec())  # Keep processing window events until the application closes


if __name__ == "__main__":  # Start automatically only when this file is run directly

    main()
