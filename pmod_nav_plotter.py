#!/usr/bin/env python3
"""
PmodNav Sensor Data Plotter

Connects to CMOD S7 via USB-UART and displays real-time scrolling plots
of accelerometer, gyroscope, magnetometer, pressure, and temperature data.

Packet format (24 bytes):
  [0]     Header (0xAA)
  [1-2]   Gyro X (int16, little-endian)
  [3-4]   Gyro Y
  [5-6]   Gyro Z
  [7-8]   Accel X (int16, little-endian)
  [9-10]  Accel Y
  [11-12] Accel Z
  [13-14] Mag X (int16, little-endian)
  [15-16] Mag Y
  [17-18] Mag Z
  [19-21] Pressure (int24, little-endian)
  [22-23] Temperature (int16, little-endian)

Usage: python pmod_nav_plotter.py [COM_PORT]
"""

import sys
import struct
import threading
import queue
import time
import csv
import os
from datetime import datetime
from collections import deque
import serial
import serial.tools.list_ports
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np

# Configuration
BAUD_RATE = 921600
PACKET_SIZE = 24
PACKET_HEADER = 0xAA
BUFFER_SIZE = 500  # Number of samples to display
UPDATE_INTERVAL = 50  # ms between plot updates

# Sensor scale factors
GYRO_SCALE = 0.00875  # deg/s per LSB (default FS)
ACCEL_SCALE = 0.000061  # g per LSB (default FS)
MAG_SCALE = 0.00014  # gauss per LSB (default FS)
PRESSURE_SCALE = 1.0 / 4096.0  # hPa per LSB
TEMP_OFFSET = 42.5  # degC offset
TEMP_SCALE = 1.0 / 480.0  # degC per LSB


class SensorDataReceiver:
    """Receives and parses sensor data from UART."""
    
    def __init__(self, port, baud_rate=BAUD_RATE):
        self.port = port
        self.baud_rate = baud_rate
        self.serial = None
        self.running = False
        self.data_queue = queue.Queue()
        self.thread = None
        self.packet_count = 0
        self.byte_count = 0
        
    def connect(self):
        """Open serial connection."""
        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baud_rate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1
            )
            print(f"Connected to {self.port} at {self.baud_rate} baud")
            return True
        except serial.SerialException as e:
            print(f"Error opening {self.port}: {e}")
            return False
    
    def disconnect(self):
        """Close serial connection."""
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        if self.serial and self.serial.is_open:
            self.serial.close()
            print("Disconnected")
    
    def start(self):
        """Start receiving data in background thread."""
        self.running = True
        self.thread = threading.Thread(target=self._receive_loop, daemon=True)
        self.thread.start()
    
    def _receive_loop(self):
        """Background thread for receiving data."""
        buffer = bytearray()
        last_debug_time = time.time()
        
        while self.running:
            try:
                # Read available data
                if self.serial.in_waiting > 0:
                    data = self.serial.read(self.serial.in_waiting)
                    buffer.extend(data)
                    self.byte_count += len(data)
                
                # Periodic debug output
                now = time.time()
                if now - last_debug_time >= 2.0:
                    print(f"[Debug] Bytes received: {self.byte_count}, Packets: {self.packet_count}, Buffer: {len(buffer)}")
                    last_debug_time = now
                
                # Process complete packets
                while len(buffer) >= PACKET_SIZE:
                    # Find header
                    try:
                        header_idx = buffer.index(PACKET_HEADER)
                        if header_idx > 0:
                            # Discard bytes before header
                            del buffer[:header_idx]
                    except ValueError:
                        # No header found, clear buffer
                        buffer.clear()
                        continue
                    
                    # Check if we have a complete packet
                    if len(buffer) >= PACKET_SIZE:
                        packet = bytes(buffer[:PACKET_SIZE])
                        del buffer[:PACKET_SIZE]
                        
                        # Parse packet
                        parsed = self._parse_packet(packet)
                        if parsed:
                            self.data_queue.put(parsed)
                            self.packet_count += 1
                
                # Small sleep to prevent busy-wait
                time.sleep(0.001)
                            
            except Exception as e:
                print(f"Receive error: {e}")
    
    def _parse_packet(self, packet):
        """Parse a 24-byte packet into sensor values."""
        if len(packet) != PACKET_SIZE or packet[0] != PACKET_HEADER:
            return None
        
        try:
            # Unpack data (little-endian)
            gyro_x = struct.unpack('<h', packet[1:3])[0]
            gyro_y = struct.unpack('<h', packet[3:5])[0]
            gyro_z = struct.unpack('<h', packet[5:7])[0]
            accel_x = struct.unpack('<h', packet[7:9])[0]
            accel_y = struct.unpack('<h', packet[9:11])[0]
            accel_z = struct.unpack('<h', packet[11:13])[0]
            mag_x = struct.unpack('<h', packet[13:15])[0]
            mag_y = struct.unpack('<h', packet[15:17])[0]
            mag_z = struct.unpack('<h', packet[17:19])[0]
            # Pressure is 24-bit
            pressure_raw = struct.unpack('<I', packet[19:22] + b'\x00')[0]
            if pressure_raw & 0x800000:  # Sign extend
                pressure_raw |= 0xFF000000
            temp = struct.unpack('<h', packet[22:24])[0]
            
            # Debug: print raw accelerometer values (every 100th packet)
            if not hasattr(self, '_debug_cnt'):
                self._debug_cnt = 0
            self._debug_cnt += 1
            if self._debug_cnt % 100 == 0:
                accel_mag = (accel_x**2 + accel_y**2 + accel_z**2)**0.5
                print(f"Raw accel: X={accel_x:6d} Y={accel_y:6d} Z={accel_z:6d} | "
                      f"Magnitude={accel_mag:.0f} LSB ({accel_mag * ACCEL_SCALE:.3f}g)")
            
            # Apply scale factors
            return {
                'gyro': (gyro_x * GYRO_SCALE, gyro_y * GYRO_SCALE, gyro_z * GYRO_SCALE),
                'accel': (accel_x * ACCEL_SCALE, accel_y * ACCEL_SCALE, accel_z * ACCEL_SCALE),
                'mag': (mag_x * MAG_SCALE, mag_y * MAG_SCALE, mag_z * MAG_SCALE),
                'pressure': pressure_raw * PRESSURE_SCALE,
                'temperature': TEMP_OFFSET + temp * TEMP_SCALE
            }
        except Exception as e:
            print(f"Parse error: {e}")
            return None
    
    def get_data(self):
        """Get all available data from queue."""
        data_list = []
        while not self.data_queue.empty():
            try:
                data_list.append(self.data_queue.get_nowait())
            except queue.Empty:
                break
        return data_list


class CSVLogger:
    """Logs sensor data to CSV file with timestamped filename."""
    
    def __init__(self, output_dir='logs'):
        self.output_dir = output_dir
        self.csv_file = None
        self.csv_writer = None
        self.sample_count = 0
        self.start_time = None
        
        # Create output directory if it doesn't exist
        if not os.path.exists(output_dir):
            os.makedirs(output_dir)
            print(f"Created log directory: {output_dir}")
    
    def start(self):
        """Open CSV file for writing."""
        # Generate filename with current date/time
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f"pmod_nav_{timestamp}.csv"
        filepath = os.path.join(self.output_dir, filename)
        
        self.csv_file = open(filepath, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        
        # Write header
        self.csv_writer.writerow([
            'sample', 'time_s',
            'accel_x_g', 'accel_y_g', 'accel_z_g',
            'gyro_x_dps', 'gyro_y_dps', 'gyro_z_dps',
            'mag_x_gauss', 'mag_y_gauss', 'mag_z_gauss',
            'pressure_hPa', 'temperature_C'
        ])
        
        self.start_time = time.time()
        self.sample_count = 0
        print(f"Logging to: {filepath}")
        return filepath
    
    def log(self, data):
        """Log a single sample to the CSV file."""
        if self.csv_writer is None:
            return
        
        elapsed = time.time() - self.start_time
        
        self.csv_writer.writerow([
            self.sample_count,
            f"{elapsed:.4f}",
            f"{data['accel'][0]:.6f}",
            f"{data['accel'][1]:.6f}",
            f"{data['accel'][2]:.6f}",
            f"{data['gyro'][0]:.4f}",
            f"{data['gyro'][1]:.4f}",
            f"{data['gyro'][2]:.4f}",
            f"{data['mag'][0]:.6f}",
            f"{data['mag'][1]:.6f}",
            f"{data['mag'][2]:.6f}",
            f"{data['pressure']:.4f}",
            f"{data['temperature']:.4f}"
        ])
        
        self.sample_count += 1
        
        # Flush periodically to ensure data is written
        if self.sample_count % 100 == 0:
            self.csv_file.flush()
    
    def stop(self):
        """Close CSV file."""
        if self.csv_file:
            self.csv_file.close()
            print(f"CSV log closed. Total samples: {self.sample_count}")
            self.csv_file = None
            self.csv_writer = None


class SensorPlotter:
    """Real-time scrolling plots for sensor data."""
    
    def __init__(self, receiver, csv_logger=None):
        self.receiver = receiver
        self.csv_logger = csv_logger
        
        # Data buffers
        self.gyro_x = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.gyro_y = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.gyro_z = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.accel_x = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.accel_y = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.accel_z = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.mag_x = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.mag_y = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.mag_z = deque([0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.pressure = deque([1013.25] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        self.temperature = deque([25] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
        
        self.x_data = np.arange(BUFFER_SIZE)
        
        # Create figures
        self._create_figures()
    
    def _create_figures(self):
        """Create single figure with 4 subplots."""
        plt.ion()  # Interactive mode
        
        # Create figure with 4 subplots (2x2 grid)
        self.fig, ((self.ax_accel, self.ax_gyro), 
                   (self.ax_mag, self.ax_env)) = plt.subplots(2, 2, figsize=(14, 10))
        self.fig.canvas.manager.set_window_title('PmodNav Sensor Data')
        self.fig.suptitle('PmodNav Real-Time Sensor Display', fontsize=14, fontweight='bold')
        
        # Accelerometer subplot
        self.ax_accel.set_title('Accelerometer (g)')
        self.ax_accel.set_xlabel('Sample')
        self.ax_accel.set_ylabel('Acceleration (g)')
        self.line_ax, = self.ax_accel.plot(self.x_data, list(self.accel_x), 'r-', label='X', linewidth=1)
        self.line_ay, = self.ax_accel.plot(self.x_data, list(self.accel_y), 'g-', label='Y', linewidth=1)
        self.line_az, = self.ax_accel.plot(self.x_data, list(self.accel_z), 'b-', label='Z', linewidth=1)
        self.ax_accel.legend(loc='upper right', fontsize=8)
        self.ax_accel.set_ylim(-2, 2)
        self.ax_accel.grid(True, alpha=0.3)
        self.text_accel = self.ax_accel.text(0.02, 0.98, '|a| = 0.000 g', transform=self.ax_accel.transAxes,
                                              fontsize=10, verticalalignment='top', fontweight='bold',
                                              bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        # Gyroscope subplot
        self.ax_gyro.set_title('Gyroscope (deg/s)')
        self.ax_gyro.set_xlabel('Sample')
        self.ax_gyro.set_ylabel('Angular Rate (deg/s)')
        self.line_gx, = self.ax_gyro.plot(self.x_data, list(self.gyro_x), 'r-', label='X', linewidth=1)
        self.line_gy, = self.ax_gyro.plot(self.x_data, list(self.gyro_y), 'g-', label='Y', linewidth=1)
        self.line_gz, = self.ax_gyro.plot(self.x_data, list(self.gyro_z), 'b-', label='Z', linewidth=1)
        self.ax_gyro.legend(loc='upper right', fontsize=8)
        self.ax_gyro.set_ylim(-250, 250)
        self.ax_gyro.grid(True, alpha=0.3)
        self.text_gyro = self.ax_gyro.text(0.02, 0.98, '|ω| = 0.00 dps', transform=self.ax_gyro.transAxes,
                                            fontsize=10, verticalalignment='top', fontweight='bold',
                                            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        # Magnetometer subplot
        self.ax_mag.set_title('Magnetometer (gauss)')
        self.ax_mag.set_xlabel('Sample')
        self.ax_mag.set_ylabel('Magnetic Field (gauss)')
        self.line_mx, = self.ax_mag.plot(self.x_data, list(self.mag_x), 'r-', label='X', linewidth=1)
        self.line_my, = self.ax_mag.plot(self.x_data, list(self.mag_y), 'g-', label='Y', linewidth=1)
        self.line_mz, = self.ax_mag.plot(self.x_data, list(self.mag_z), 'b-', label='Z', linewidth=1)
        self.ax_mag.legend(loc='upper right', fontsize=8)
        self.ax_mag.set_ylim(-1, 1)
        self.ax_mag.grid(True, alpha=0.3)
        self.text_mag = self.ax_mag.text(0.02, 0.98, '|B| = 0.000 gauss', transform=self.ax_mag.transAxes,
                                          fontsize=10, verticalalignment='top', fontweight='bold',
                                          bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        # Environment subplot (Pressure + Temperature with dual y-axis)
        self.ax_env.set_title('Pressure & Temperature')
        self.ax_env.set_xlabel('Sample')
        self.ax_env.set_ylabel('Pressure (hPa)', color='m')
        self.line_press, = self.ax_env.plot(self.x_data, list(self.pressure), 'm-', label='Pressure', linewidth=1)
        self.ax_env.tick_params(axis='y', labelcolor='m')
        self.ax_env.set_ylim(950, 1050)
        self.ax_env.grid(True, alpha=0.3)
        
        # Secondary y-axis for temperature
        self.ax_temp = self.ax_env.twinx()
        self.ax_temp.set_ylabel('Temperature (°C)', color='c')
        self.line_temp, = self.ax_temp.plot(self.x_data, list(self.temperature), 'c-', label='Temperature', linewidth=1)
        self.ax_temp.tick_params(axis='y', labelcolor='c')
        self.ax_temp.set_ylim(0, 50)
        
        # Combined legend for environment subplot
        lines = [self.line_press, self.line_temp]
        labels = ['Pressure', 'Temperature']
        self.ax_env.legend(lines, labels, loc='upper right', fontsize=8)
        
        # Adjust layout to prevent overlap
        self.fig.tight_layout(rect=[0, 0, 1, 0.96])
        self.fig.canvas.draw()
    
    def update(self, frame):
        """Update all plots with new data."""
        # Get new data
        data_list = self.receiver.get_data()
        
        # Debug: show packet count occasionally
        if frame % 50 == 0 and data_list:
            print(f"Frame {frame}: Received {len(data_list)} packets")
        
        for data in data_list:
            self.gyro_x.append(data['gyro'][0])
            self.gyro_y.append(data['gyro'][1])
            self.gyro_z.append(data['gyro'][2])
            self.accel_x.append(data['accel'][0])
            self.accel_y.append(data['accel'][1])
            self.accel_z.append(data['accel'][2])
            self.mag_x.append(data['mag'][0])
            self.mag_y.append(data['mag'][1])
            self.mag_z.append(data['mag'][2])
            self.pressure.append(data['pressure'])
            self.temperature.append(data['temperature'])
            
            # Log to CSV
            if self.csv_logger:
                self.csv_logger.log(data)
        
        # Update plot data
        self.line_gx.set_ydata(list(self.gyro_x))
        self.line_gy.set_ydata(list(self.gyro_y))
        self.line_gz.set_ydata(list(self.gyro_z))
        
        self.line_ax.set_ydata(list(self.accel_x))
        self.line_ay.set_ydata(list(self.accel_y))
        self.line_az.set_ydata(list(self.accel_z))
        
        self.line_mx.set_ydata(list(self.mag_x))
        self.line_my.set_ydata(list(self.mag_y))
        self.line_mz.set_ydata(list(self.mag_z))
        
        self.line_press.set_ydata(list(self.pressure))
        self.line_temp.set_ydata(list(self.temperature))
        
        # Calculate and update magnitude displays
        ax, ay, az = self.accel_x[-1], self.accel_y[-1], self.accel_z[-1]
        accel_mag = np.sqrt(ax**2 + ay**2 + az**2)
        self.text_accel.set_text(f'|a| = {accel_mag:.3f} g')
        
        gx, gy, gz = self.gyro_x[-1], self.gyro_y[-1], self.gyro_z[-1]
        gyro_mag = np.sqrt(gx**2 + gy**2 + gz**2)
        self.text_gyro.set_text(f'|ω| = {gyro_mag:.2f} dps')
        
        mx, my, mz = self.mag_x[-1], self.mag_y[-1], self.mag_z[-1]
        mag_mag = np.sqrt(mx**2 + my**2 + mz**2)
        self.text_mag.set_text(f'|B| = {mag_mag:.3f} gauss')
        
        # Auto-scale pressure and temperature
        if len(data_list) > 0:
            press_min = min(self.pressure) - 5
            press_max = max(self.pressure) + 5
            self.ax_env.set_ylim(press_min, press_max)
            
            temp_min = min(self.temperature) - 2
            temp_max = max(self.temperature) + 2
            self.ax_temp.set_ylim(temp_min, temp_max)
        
        # Redraw the single figure
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        
        return (self.line_gx, self.line_gy, self.line_gz,
                self.line_ax, self.line_ay, self.line_az,
                self.line_mx, self.line_my, self.line_mz,
                self.line_press, self.line_temp)
    
    def run(self):
        """Start the animation loop."""
        # Create animation for the single figure
        self.ani = FuncAnimation(
            self.fig,
            self.update,
            interval=UPDATE_INTERVAL,
            blit=False,
            cache_frame_data=False
        )
        
        # Keep reference to prevent garbage collection
        self._keep_alive = self.ani
        
        # Block until window is closed
        plt.show(block=True)


def list_serial_ports():
    """List available serial ports."""
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No serial ports found")
        return []
    
    print("Available serial ports:")
    for i, port in enumerate(ports):
        print(f"  [{i}] {port.device} - {port.description}")
    return [p.device for p in ports]


def main():
    """Main entry point."""
    print("PmodNav Sensor Data Plotter")
    print("=" * 40)
    
    # Determine COM port
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        # List ports and let user choose
        ports = list_serial_ports()
        if not ports:
            print("Please connect the CMOD S7 and try again")
            return
        
        if len(ports) == 1:
            port = ports[0]
            print(f"Using {port}")
        else:
            try:
                idx = int(input("Select port number: "))
                port = ports[idx]
            except (ValueError, IndexError):
                print("Invalid selection")
                return
    
    # Create receiver and connect
    receiver = SensorDataReceiver(port)
    if not receiver.connect():
        return
    
    # Start receiving
    receiver.start()
    
    # Create CSV logger
    csv_logger = CSVLogger(output_dir='logs')
    csv_logger.start()
    
    # Create plotter and run
    plotter = SensorPlotter(receiver, csv_logger)
    
    try:
        plotter.run()
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        csv_logger.stop()
        receiver.disconnect()


if __name__ == "__main__":
    main()
