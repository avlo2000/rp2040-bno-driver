#!/usr/bin/env python3
"""
Python script to read acceleration data from RP2040 BNO08x driver
using pyserial to communicate with the device via USB serial.
"""

import serial
import serial.tools.list_ports
import struct
import time
import re
import rerun as rr

class FPSEstimator:
    def __init__(self, window_size=100):
        """
        Initialize FPS estimator
        
        Args:
            window_size: Number of samples to keep for moving average
        """
        self.window_size = window_size
        self.device_timestamps = []  # Device timestamps in microseconds
        self.python_timestamps = []  # Python timestamps for reporting
        self.last_report_time = time.time()
        self.total_samples = 0
        self.start_time = time.time()
        self.first_device_timestamp = None
        
    def add_sample(self, device_timestamp_us=None):
        """Add a new data sample timestamp"""
        current_time = time.time()
        self.python_timestamps.append(current_time)
        self.total_samples += 1
        
        if device_timestamp_us is not None:
            self.device_timestamps.append(device_timestamp_us)
            if self.first_device_timestamp is None:
                self.first_device_timestamp = device_timestamp_us
        
        # Keep only the most recent samples for moving average
        if len(self.python_timestamps) > self.window_size:
            self.python_timestamps.pop(0)
        if len(self.device_timestamps) > self.window_size:
            self.device_timestamps.pop(0)
            
        # Report every second
        if current_time - self.last_report_time >= 1.0:
            self.report_fps()
            self.last_report_time = current_time
            
    def get_current_fps(self):
        """Calculate current FPS based on recent samples"""
        # Use device timestamps if available for more accurate measurement
        if len(self.device_timestamps) >= 2:
            time_span_us = self.device_timestamps[-1] - self.device_timestamps[0]
            time_span_s = time_span_us / 1_000_000.0  # Convert to seconds
            if time_span_s <= 0:
                return 0.0
            return (len(self.device_timestamps) - 1) / time_span_s
        
        # Fall back to Python timestamps
        if len(self.python_timestamps) < 2:
            return 0.0
            
        time_span = self.python_timestamps[-1] - self.python_timestamps[0]
        if time_span <= 0:
            return 0.0
            
        return (len(self.python_timestamps) - 1) / time_span
        
    def get_average_fps(self):
        """Calculate average FPS since start"""
        elapsed_time = time.time() - self.start_time
        if elapsed_time <= 0:
            return 0.0
            
        return self.total_samples / elapsed_time
    
    def get_device_runtime_ms(self):
        """Get device runtime in milliseconds based on timestamps"""
        if self.first_device_timestamp is None or len(self.device_timestamps) == 0:
            return 0.0
        return (self.device_timestamps[-1] - self.first_device_timestamp) / 1000.0
        
    def report_fps(self):
        """Print FPS statistics"""
        current_fps = self.get_current_fps()
        average_fps = self.get_average_fps()
        elapsed_time = time.time() - self.start_time
        device_runtime_ms = self.get_device_runtime_ms()
        
        # Show latest device timestamp if available
        latest_timestamp = ""
        if len(self.device_timestamps) > 0:
            latest_us = self.device_timestamps[-1]
            latest_timestamp = f"| Device: {latest_us:12d}μs ({device_runtime_ms:8.1f}ms runtime)"
        
        print(f"Data Rate - Current: {current_fps:6.2f} Hz | Average: {average_fps:6.2f} Hz | "
              f"Samples: {self.total_samples:6d} | Python: {elapsed_time:6.1f}s {latest_timestamp}")
        
        # Log to rerun as well
        rr.log("fps/current", rr.Scalars(current_fps))
        rr.log("fps/average", rr.Scalars(average_fps))

class RP2040AccelerationReader:
    def __init__(self, port=None, baudrate=115200):
        """
        Initialize the serial connection to RP2040
        
        Args:
            port: Serial port (e.g., 'COM3' on Windows, '/dev/ttyUSB0' on Linux)
                  If None, will try to auto-detect
            baudrate: Serial communication speed
        """
        self.port = port
        self.baudrate = baudrate
        self.serial_conn = None
        self.fps_estimator = FPSEstimator()
        
        # Velocity integration state
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.velocity_z = 0.0
        self.last_timestamp_us = None
        self.last_acc_x = 0.0
        self.last_acc_y = 0.0
        self.last_acc_z = 0.0

        rr.init("rp2040_acceleration_reader", spawn=True)
        
    def find_rp2040_port(self):
        """Auto-detect RP2040 serial port"""
        ports = serial.tools.list_ports.comports()
        
        for port in ports:
            # Look for Raspberry Pi Pico or generic USB serial
            if (port.vid == 0x2E8A or  # Raspberry Pi Foundation
                'pico' in port.description.lower() or
                'usb serial' in port.description.lower()):
                print(f"Found potential RP2040 at {port.device}: {port.description}")
                return port.device

        if ports:
            print(f"No RP2040 detected, trying first available port: {ports[0].device}")
            return ports[0].device
            
        return None
        
    def connect(self):
        """Connect to the RP2040 device"""
        if self.port is None:
            self.port = self.find_rp2040_port()
            
        if self.port is None:
            raise ValueError("No serial ports found")
            
        try:
            self.serial_conn = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=1.0,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS
            )
            
            # Give it a moment to establish connection
            time.sleep(2)
            
            print(f"Connected to {self.port} at {self.baudrate} baud")
            
        except serial.SerialException as e:
            raise ValueError(f"Could not connect to {self.port}: {e}")
            
    def read_data(self, timeout=1.0):
        """Read data from the device"""
        if not self.serial_conn or not self.serial_conn.is_open:
            raise ValueError("Serial connection not established")
            
        try:
            # Set timeout for this read
            old_timeout = self.serial_conn.timeout
            self.serial_conn.timeout = timeout
            
            line = self.serial_conn.readline()
            
            # Restore original timeout
            self.serial_conn.timeout = old_timeout
            
            if line:
                return line.decode('utf-8', errors='ignore').strip()
            return None
            
        except serial.SerialException as e:
            print(f"Serial Error: {e}")
            return None
            
    def parse_hex_acceleration(self, hex_string):
        hex_bytes = re.findall(r'[0-9A-Fa-f]{2}', hex_string)
        
        if len(hex_bytes) != 20:  # 8 bytes timestamp + 12 bytes (3 floats)
            return None

        byte_data = bytes([int(b, 16) for b in hex_bytes])

        try:
            # Unpack timestamp (uint64_t) and 3 floats
            timestamp_us, acc_x, acc_y, acc_z = struct.unpack('<Qfff', byte_data)
            return timestamp_us, acc_x, acc_y, acc_z
        except struct.error:
            return None
    
    def integrate_velocity(self, timestamp_us, acc_x, acc_y, acc_z):
        """
        Integrate acceleration to get velocity using trapezoidal rule
        
        Args:
            timestamp_us: Current timestamp in microseconds
            acc_x, acc_y, acc_z: Acceleration components in m/s²
            
        Returns:
            tuple: (velocity_x, velocity_y, velocity_z) in m/s
        """
        if self.last_timestamp_us is None:
            # First sample - initialize
            self.last_timestamp_us = timestamp_us
            self.last_acc_x = acc_x
            self.last_acc_y = acc_y
            self.last_acc_z = acc_z
            return self.velocity_x, self.velocity_y, self.velocity_z
        
        # Calculate time difference in seconds
        dt_us = timestamp_us - self.last_timestamp_us
        dt_s = dt_us / 1_000_000.0
        
        # Skip if time difference is too large (likely a reset or gap)
        if dt_s > 0.1:  # Skip if gap > 100ms
            self.last_timestamp_us = timestamp_us
            self.last_acc_x = acc_x
            self.last_acc_y = acc_y
            self.last_acc_z = acc_z
            return self.velocity_x, self.velocity_y, self.velocity_z
        
        # Trapezoidal integration: v = v0 + (a0 + a1) * dt / 2
        self.velocity_x += (self.last_acc_x + acc_x) * dt_s / 2.0
        self.velocity_y += (self.last_acc_y + acc_y) * dt_s / 2.0
        self.velocity_z += (self.last_acc_z + acc_z) * dt_s / 2.0
        
        # Update last values
        self.last_timestamp_us = timestamp_us
        self.last_acc_x = acc_x
        self.last_acc_y = acc_y
        self.last_acc_z = acc_z
        
        return self.velocity_x, self.velocity_y, self.velocity_z
    
    def reset_velocity(self):
        """Reset velocity integration state"""
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.velocity_z = 0.0
        self.last_timestamp_us = None
        print("Velocity integration reset")
            
    def read_acceleration_stream(self):
        """Continuously read and parse acceleration data, tracking FPS and integrating velocity"""
        print("Starting data stream monitoring...")
        print("Data Rate will be reported every second")
        print("Now includes device timestamps in microseconds")
        print("Integrating acceleration to velocity")
        print("Press 'r' + Enter during execution to reset velocity integration")
        print("-" * 80)
        
        while True:
            try:
                line = self.read_data()
                if line:
                    result = self.parse_hex_acceleration(line)
                    
                    if result:
                        timestamp_us, acc_x, acc_y, acc_z = result
                        
                        # Integrate acceleration to get velocity
                        vel_x, vel_y, vel_z = self.integrate_velocity(timestamp_us, acc_x, acc_y, acc_z)
                        
                        # Log data to rerun with timestamp
                        rr.set_time_nanos("time", timestamp_us * 1000)  # Convert to nanoseconds
                        rr.log("sensors/acceleration", rr.Scalars([acc_x, acc_y, acc_z]))
                        rr.log("computed/velocity", rr.Scalars([vel_x, vel_y, vel_z]))

                        # Add sample to FPS estimator with device timestamp
                        self.fps_estimator.add_sample(timestamp_us)
                        
                    else:
                        # Still count failed parses as data attempts
                        non_hex_count = len(re.findall(r'[0-9A-Fa-f]{2}', line))
                        if non_hex_count > 0:  # Only if it looks like it might be hex data
                            print(f"Parse failed - Expected 20 hex bytes, got {non_hex_count}: {line[:50]}...")

            except KeyboardInterrupt:
                print("\nStopping...")
                # Print final statistics
                final_fps = self.fps_estimator.get_average_fps()
                total_samples = self.fps_estimator.total_samples
                runtime = time.time() - self.fps_estimator.start_time
                device_runtime = self.fps_estimator.get_device_runtime_ms()
                
                print(f"\nFinal Statistics:")
                print(f"Python Runtime: {runtime:.1f} seconds")
                print(f"Device Runtime: {device_runtime:.1f} milliseconds")
                print(f"Total Samples: {total_samples}")
                print(f"Average Data Rate: {final_fps:.2f} Hz")
                print(f"Final Velocity: X={self.velocity_x:.4f}, Y={self.velocity_y:.4f}, Z={self.velocity_z:.4f} m/s")
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(1)
                
    def disconnect(self):
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            print("Serial connection closed")
            

def main():
    print("RP2040 Acceleration Data Reader (Serial)")
    print("========================================")

    reader = RP2040AccelerationReader()  # Auto-detect
    
    try:
        print("Connecting to device...")
        reader.connect()
        print("Connected! Reading acceleration data...")
        print("Press Ctrl+C to stop")
        print()
        
        reader.read_acceleration_stream()
        
    except ValueError as e:
        print(f"Connection error: {e}")
        print("\nTroubleshooting:")
        print("1. Make sure the RP2040 is connected via USB")
        print("2. Check that the device is running the acceleration firmware")
        print("3. Try specifying a specific COM port manually")
        print("4. Check Device Manager (Windows) or dmesg (Linux) for USB serial devices")
        print("\nAvailable serial ports:")
        ports = serial.tools.list_ports.comports()
        for port in ports:
            print(f"  {port.device}: {port.description}")
        
    except Exception as e:
        print(f"Unexpected error: {e}")
        
    finally:
        reader.disconnect()
        

if __name__ == "__main__":
    main()
