'''
Copyright (c) 2025-2027 George White

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
'''

import asyncio
import aioserial

from serial.tools import list_ports
from serial.serialutil import SerialException

from blinka_firmata.firmata_constants import FirmataConstants
from blinka_firmata.firmata_events import FirmataEvents
from blinka_firmata.firmata_utility import *

from typing import Optional

import logging
logger = logging.getLogger(__name__)
log_numeric_level = getattr(logging, '', logging.WARNING)
logging.basicConfig(level=log_numeric_level)

class Firmata:
	def __init__(
			self,
			port:Optional[str]=None,
			baud:int=115200,
			reset_period:int=4,
			loop:Optional[asyncio.AbstractEventLoop]=None
		):
		self._port:Optional[str] = port
		self._baudrate:int = baud
		self._device:Optional[aioserial.AioSerial] = None
		self._reset_period:int = reset_period
		# Firmata typically polls its pins every 19ms; this can be set as low as 10ms
		self._sampling_interval_ms:int = 19
		self._loop:Optional[asyncio.AbstractEventLoop] = loop
		self._data_handler_task:Optional[asyncio.Task] = None
		self._connection_state:bool = False
		self.is_i2c_configured = False

		# response data for queries and reports
		self._report_data = {
			FirmataConstants.ANALOG_MAPPING_RESPONSE: None,
			FirmataConstants.CAPABILITY_RESPONSE: None,
			FirmataConstants.PIN_STATE_RESPONSE: None,
			FirmataConstants.REPORT_VERSION: "",
			FirmataConstants.REPORT_FIRMWARE: "",
			FirmataConstants.STRING_DATA: "",
			FirmataConstants.SAMPLING_INTERVAL: 19
		}

		# callback registry for Firmata data events, e.g., digital or analog reports
		self.callbacks = FirmataEvents()

		# flags to see if we're waiting for a response to a query
		self.PENDING_ANALOG_MAPPING_RESPONSE = False
		self.PENDING_CAPABILITY_RESPONSE = False
		self.PENDING_PIN_STATE_RESPONSE = False
		self.PENDING_SAMPLING_INTERVAL_QUERY = False

		# flag to set if Firmata connects, but does not seem to have sysex support
		self.CONNECTED_WITHOUT_SYSEX = False

		# digital port data	
		self._digital_ports = [0x00, 0x00, 0x00,
						 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]

		# references to callback functions for incoming data

	@property
	def port(self) -> Optional[str]:
		return self._port
	
	@port.setter
	def port(self, value:str):
		if self._connection_state:
			raise ConnectionError("Cannot change port while connected")
		self._port = value

	@property
	def is_connected(self) -> bool:
		return self._connection_state

	@property
	def baudrate(self) -> int:
		return self._baudrate
	
	@baudrate.setter
	def baudrate(self, value: int):
		if self._device is not None:
			self._device.baudrate = value
			self._baudrate = self._device.baudrate

	@property
	def firmata_protocol(self) -> Optional[str]:
		return self._report_data.get(FirmataConstants.REPORT_VERSION)
	
	@property
	def firmata_firmware(self) -> Optional[str]:
		return self._report_data.get(FirmataConstants.REPORT_FIRMWARE)

	@property
	def capability_map(self) -> Optional[list]:
		return self._report_data.get(FirmataConstants.CAPABILITY_RESPONSE)
	
	@property
	def readable_capability_map(self) -> Optional[dict]:
		return translate_capability_map(self.capability_map)
	
	@property
	def analog_map(self) -> Optional[list]:
		return self._report_data.get(FirmataConstants.ANALOG_MAPPING_RESPONSE)
	
	@property
	def analog_pins(self) -> Optional[tuple]:
		return get_analog_pins(self.analog_map)

	@property
	def sampling_interval_ms(self) -> int:
		return self._sampling_interval_ms

	@property 
	def loop(self) -> Optional[asyncio.AbstractEventLoop]:
		if self._loop:
			return self._loop
		else:
			return asyncio.get_running_loop()
	
	@loop.setter
	def loop(self, value: Optional[asyncio.AbstractEventLoop]):
		self._loop = value

	async def connect(self, timeout=5):
		if self._port:
			try:
				await self._connect_device(timeout)
			except ConnectionAbortedError:
				pass
		else:
			await self._find_firmata(timeout)

	async def disconnect(self):
		try:
			await self._data_handler_task.cancel() # type: ignore
		except:
			pass
		finally:
			self.PENDING_ANALOG_MAPPING_RESPONSE = False
			self.PENDING_CAPABILITY_RESPONSE = False
			self.PENDING_PIN_STATE_RESPONSE = False
			self.PENDING_SAMPLING_INTERVAL_QUERY = False
			self.CONNECTED_WITHOUT_SYSEX = False
			self._report_data = {
				FirmataConstants.ANALOG_MAPPING_RESPONSE: None,
				FirmataConstants.CAPABILITY_RESPONSE: None,
				FirmataConstants.PIN_STATE_RESPONSE: None,
				FirmataConstants.REPORT_VERSION: "",
				FirmataConstants.REPORT_FIRMWARE: "",
				FirmataConstants.STRING_DATA: "",
				FirmataConstants.SAMPLING_INTERVAL: 19
			}
			self.callbacks = FirmataEvents()
			self._device.close() # type: ignore
			self.is_i2c_configured = False
			self._connection_state = False
			logger.info(f"Disconnected Firmata device at {self._port}")

	async def _connect_device(self, timeout):
		logger.info(f"Connecting to {self._port}…")
		try:
			self._device = aioserial.AioSerial(
				port=self._port,
				baudrate=self._baudrate,
				timeout=timeout,
				write_timeout=0
			)

			self._data_handler_task = self.loop.create_task(self._firmata_data_handler()) # type: ignore

			# try to get Firmata info
			# on connection, Firmata sends responses for protocol and firmware version 
			# unprompted. We'll wait for a bit to see if these show up. If not, we'll
			# timeout and disconnect.
			try:
				async with asyncio.timeout(timeout):
					await self._check_firmata_protocol()
			except asyncio.TimeoutError:
				# we seem to have connected, but got no Sysex responses
				if self.CONNECTED_WITHOUT_SYSEX and self.firmata_protocol != "":
					logger.warning("This Firmata does not support Sysex")
				else:
					# await self.disconnect()
					logger.error(f"Device at {self._port} is not running Firmata")
					raise ConnectionAbortedError(f"Closed connection to {self._port}")

		except SerialException:
			logger.error(f"Failed to connect to {self._port}")
			pass

	'''
	
	'''		
	async def _check_firmata_protocol(self):
		logger.info("Waiting to get Firmata firmware protocol version…")
		while self._report_data.get(FirmataConstants.REPORT_VERSION) == "":
			await asyncio.sleep(0)
		logger.info(f"Connected to Firmata device at {self._port} with protocol version {self.firmata_protocol}")
		while self._report_data.get(FirmataConstants.REPORT_FIRMWARE) == "":
			await asyncio.sleep(0)
		logger.info(f"Firmata firmware: {self.firmata_firmware}")
		# Ok, we got some firmware info, but we haven't confirmed that Sysex can be received by Firmata
		self.CONNECTED_WITHOUT_SYSEX = True
		# Let's query the firmware to see what's available
		await self.get_capability_map()
		# if we get here before timeout, the Sysex is working and we can clear the flag
		self.CONNECTED_WITHOUT_SYSEX = False
		await self.get_analog_map()
		self._connection_state = True
			

	async def _find_firmata(self, timeout):
		logger.info("Checking for Firmata devices…")
		ports = list_ports.comports()
		# Find candidate devices
		for port in ports:
			if port.pid is not None:
				# Open the candidate port and see if it could be a Firmata device
				logger.info(f"Trying {port.device}…")
				self._port = port.device
				try:
					await self._connect_device(timeout)
					if self.firmata_protocol is not None:
					# ok, we found a Firmata device, we're going to stop looking
						break
				except Exception:
					pass

	# basic command sender
	async def _firmata_command(self, command):
		command_bytes = bytes(command)
		try:
			response = await self._device.write_async(command_bytes) # type: ignore
		except SerialException:
			raise RuntimeError('failed to send command')
		return response

	# system exclusive (sysex) command sender
	async def _firmata_sysex_command(self, command, data=[]):
		# create the basic command
		sysex_command = [FirmataConstants.START_SYSEX, command, FirmataConstants.END_SYSEX]
		# splice data into the command
		sysex_command[2:1] = data
		await self._firmata_command(sysex_command)

	# event handler for incoming data from the firmware
	async def _firmata_data_handler(self):
		while True:
			incoming = await self._device.read_async() # type: ignore

			# guard against empty bytes returned
			if incoming:
				incoming = ord(incoming)
			else:
				continue

			if incoming == FirmataConstants.REPORT_VERSION:
				await self._handle_report_version()

			if incoming == FirmataConstants.START_SYSEX:
				await self._handle_sysex()

			if incoming in FirmataConstants.DIGITAL_MESSAGE_PORTS:
				await self._digital_event_handler(incoming)

			if incoming in FirmataConstants.ANALOG_MESSAGE_PINS:
				await self._analog_event_handler(incoming)

			await asyncio.sleep(0)

	async def _handle_report_version(self):
		# read the next two bytes to get the version number
		major, minor = bytearray(await self._device.read_async(size=2)) # type: ignore
		self._report_data[FirmataConstants.REPORT_VERSION] = f"{major}.{minor}"		

	async def _handle_sysex(self):
		# what type of sysex is this?
		incoming = ord(await self._device.read_async()) # type: ignore
		sysex_handler = await self._sysex_handler_factory(incoming)
		sysex_callback = await self._sysex_callback_factory(incoming)

		sysex = await sysex_handler()
		self._report_data[incoming] = sysex
		
		# fire callback for sysex responses, e.g., from an I2C read
		await sysex_callback(sysex)

	async def _sysex_handler_factory(self, report_type):
		if report_type == FirmataConstants.REPORT_FIRMWARE:
			return self._build_sysex_firmware

		if report_type == FirmataConstants.STRING_DATA:
			return self._build_sysex_string
		
		if report_type == FirmataConstants.ANALOG_MAPPING_RESPONSE:
			self.PENDING_ANALOG_MAPPING_RESPONSE = False
			return self._build_sysex
		
		if report_type == FirmataConstants.CAPABILITY_RESPONSE:
			self.PENDING_CAPABILITY_RESPONSE = False
			return self._build_sysex

		if report_type == FirmataConstants.PIN_STATE_RESPONSE:
			self.PENDING_PIN_STATE_RESPONSE = False
			return self._build_sysex
			
		if report_type == FirmataConstants.SAMPLING_INTERVAL:
			self.PENDING_SAMPLING_INTERVAL_QUERY = False
			return self._build_sysex_sampling_interval
		
		if report_type == FirmataConstants.I2C_REPLY:
			return self._build_sysex_i2c
		
		return self._build_sysex
	
	async def _null_sysex_handler(self, _):
		pass

	async def _sysex_callback_factory(self, sysex_type):
		if sysex_type == FirmataConstants.I2C_REPLY:
			return self._i2c_event_handler
		
		return self._null_sysex_handler
 
	async def _build_sysex(self) -> list:
		sysex = []
		incoming = None
		
		while incoming is not FirmataConstants.END_SYSEX:
			incoming = ord(await self._device.read_async()) # type: ignore

			if incoming is not FirmataConstants.END_SYSEX:
				sysex.append(incoming)

		return sysex

	async def _build_sysex_firmware(self) -> str:
		# get the firmware version number before the rest
		fw_major, fw_minor = bytearray(await self._device.read_async(size=2)) # type: ignore
		sysex = await self._build_sysex_string()
		s = f"{fw_major}.{fw_minor} {sysex}"
		return s

	'''
	Firmata sends strings as two bytes per character, LSB then MSB.
	'''
	async def _build_sysex_string(self) -> str:
		sysex = []
		incoming = None
		lsb = None
		msb = None

		while incoming is not FirmataConstants.END_SYSEX:
			incoming = ord(await self._device.read_async()) # type: ignore
			if incoming is FirmataConstants.END_SYSEX:
				break
			else:
				lsb = incoming
				msb = ord(await self._device.read_async()) # type: ignore
				sysex.append(lsb + msb)

		s = "".join(chr(c) for c in sysex)
		return s
		
	async def _build_sysex_sampling_interval(self) -> int:
		sysex = await self._build_sysex()
		return from_7bit(sysex)
	
	async def _build_sysex_i2c(self) -> dict:
		# the first two bytes are the I2C device address
		addr_lsb, addr_msb = bytearray(await self._device.read_async(size=2)) # type: ignore
		addr = from_7bit([addr_lsb, addr_msb])
		# next two bytes are the register address
		reg_lsb, reg_msb = bytearray(await self._device.read_async(size=2)) # type: ignore
		reg = from_7bit([reg_lsb, reg_msb])
		# all other bytes are data
		sysex = await self._build_sysex()
		return {"addr": addr, "reg": reg, "data": sysex}

	# firmware info and control
	async def report_version(self):
		"""
		Query the Firmata protocol version supported by the firmware
		"""
		return await self._firmata_command((FirmataConstants.REPORT_VERSION).to_bytes())

	async def report_firmware(self):
		"""
		Query the name and version of the firmware
		"""
		return await self._firmata_sysex_command((FirmataConstants.REPORT_FIRMWARE).to_bytes())
	
	async def reset_firmata(self):
		await self._firmata_command((FirmataConstants.SYSTEM_RESET).to_bytes())
		await asyncio.sleep(self._reset_period)

	async def set_sampling_interval(self, interval:int):
		if interval < 10:
			raise ValueError("Sampling interval cannot be less than 10ms")
		data = to_7bit(interval)
		await self._firmata_sysex_command(FirmataConstants.SAMPLING_INTERVAL, data)
		self._sampling_interval_ms = interval

	# queries
	async def _analog_mapping_query(self):
		"""
		Query the mapping of analog pins defined by the firmware
		"""
		await self._firmata_sysex_command(FirmataConstants.ANALOG_MAPPING_QUERY)

	async def _capability_query(self):
		"""
		Query the capabilities (modes) available for the pins defined by the firmware
		"""
		await self._firmata_sysex_command(FirmataConstants.CAPABILITY_QUERY)

	async def _pin_state_query(self, pin:int):
		"""
		Query the state of a pin; the response is dependent on the current mode
		"""
		await self._firmata_sysex_command(FirmataConstants.PIN_STATE_QUERY, [pin])

	async def _sampling_interval_query(self):
		"""
		Query to get current sampling rate from the firmware
		"""
		await self._firmata_sysex_command(FirmataConstants.SAMPLING_INTERVAL_QUERY)

	# device information
	async def get_analog_map(self):
		self.PENDING_ANALOG_MAPPING_RESPONSE = True
		await self._analog_mapping_query()
		while self.PENDING_ANALOG_MAPPING_RESPONSE:
			await asyncio.sleep(0.01)

	async def get_capability_map(self):
		self.PENDING_CAPABILITY_RESPONSE = True
		await self._capability_query()
		while self.PENDING_CAPABILITY_RESPONSE:
			await asyncio.sleep(0.01)
			
	async def get_sampling_interval(self):
		self.PENDING_SAMPLING_INTERVAL_QUERY = True
		await self._sampling_interval_query()
		while self.PENDING_SAMPLING_INTERVAL_QUERY:
			await asyncio.sleep(0.01)
		return self._report_data[FirmataConstants.SAMPLING_INTERVAL]

	# pin management
	async def set_pin_mode(self, pin:int, mode:int):
		command = (FirmataConstants.SET_PIN_MODE, pin, mode)
		await self._firmata_command(command)

		if mode is FirmataConstants.PIN_MODE_ANALOG:
			await self.set_analog_pin_reporting(pin, enable=True)
		elif mode is FirmataConstants.PIN_MODE_INPUT or mode is FirmataConstants.PIN_MODE_PULLUP:
			if pin in self.analog_pins: # type: ignore
				await self.set_analog_pin_reporting(pin, enable=False)
			await self.set_digital_port_reporting(pin, enable=True)

		# give the system a moment to set the new pin mode
		await asyncio.sleep(0.05)
	
	async def get_pin_state(self, pin:int) -> tuple:
		self.PENDING_PIN_STATE_RESPONSE = True
		await self._pin_state_query(pin)
		while self.PENDING_PIN_STATE_RESPONSE:
			await asyncio.sleep(0.01)
		report = self._report_data[FirmataConstants.PIN_STATE_RESPONSE]
		return report

	# digital pin operations
	async def set_digital_port_reporting(self, pin: int, enable:bool=True):
		port, _ = pin_port_and_mask(pin)
		if enable:
			command = (FirmataConstants.REPORT_DIGITAL + port, 1)
		else:
			command = (FirmataConstants.REPORT_DIGITAL + port, 0)
		await self._firmata_command(command)

	async def digital_write(self, pin:int, value:bool, use_port=False) -> None:
		"""
		Set a digital pin, either directly or via the port-pin

		:param pin: Arduino pin number to set

		:param value: Value to set the pin (True or False)

		:param use_port: Use port-pin to set the pin value; port is calculated automatically
		"""
		pin_value = 0
		if value:
			pin_value = 1
		
		if use_port:
			port, mask = pin_port_and_mask(pin)
			if pin_value == 1:
				self._digital_ports[port] |= mask
			else:
				self._digital_ports[port] &= ~mask
			command = [FirmataConstants.DIGITAL_MESSAGE + port] + to_7bit(self._digital_ports[port])
		else:
			command = (FirmataConstants.SET_DIGITAL_PIN_VALUE, pin, pin_value)
		await self._firmata_command(command)
	
	async def _digital_event_handler(self, incoming):
		# determine the port based on the initial message byte
		port = port_from_data(incoming)
		# read the LSB and MSB from
		LSB, MSB = await self._device.read_async(size=2) # type: ignore
		data = from_7bit([LSB, MSB])
		start = port * 8
		# emit events for incoming pin data
		for pin in range(start, start + 8):
			value = data & 0x01
			await self.callbacks.handle_event(pin, FirmataConstants.DIGITAL_MESSAGE, port, value)
			data >>= 1

	# analog pin operations	
	async def set_analog_pin_reporting(self, pin, enable=True):
		if isinstance(pin, str):
			pin = self._translate_analog_pin(pin)
		if enable:
			command = (FirmataConstants.REPORT_ANALOG + pin, 1)
		else:
			command = (FirmataConstants.REPORT_ANALOG + pin, 0)
		await self._firmata_command(command)

	async def set_extended_report_analog(self, pin:int, enable:bool=True):
		if enable:
			command = (pin,1)
		else:
			command = (pin, 0)
		await self._firmata_sysex_command(FirmataConstants.EXTENDED_REPORT_ANALOG, command)

	async def pwm_write(self, pin:int, value:int):
		"""
		Write a analog value to a pin

		:param pin: Arduino pin number to set

		: param value:  Value to set the pin (0x0 - 0x4000)
		"""
		pwm_pin = FirmataConstants.ANALOG_MESSAGE + pin
		if pwm_pin < 0xf0:
			command = [pwm_pin] + to_7bit(value)
			await self._firmata_command(command)
		else:
			data = [pin] + to_7bit(value) + [(value >> 14) & 0x7f]
			await self._firmata_sysex_command(FirmataConstants.EXTENDED_ANALOG, data)

	async def _analog_event_handler(self, incoming):
		pin = incoming - 210
		# read the LSB and MSB from the response
		LSB, MSB = await self._device.read_async(size=2)  # type: ignore
		data = from_7bit([LSB, MSB])
		await self.callbacks.handle_event(pin, FirmataConstants.ANALOG_MESSAGE, value=data)

	def _translate_analog_pin(self, analog_pin:str) -> int:
		try:
			possible_pin = analog_pin.upper().lstrip("A")
			if possible_pin.isnumeric():
				return self.analog_map.index(int(possible_pin)) # type: ignore
			else:
				raise Exception(f"{analog_pin} is not a valid analog pin")
		except:
			raise Exception(f"{analog_pin} is not a valid analog pin")

	# I2C operations
	async def i2c_config(self, delay=0):
		await self._firmata_sysex_command(FirmataConstants.I2C_CONFIG, to_7bit(delay))
		self.is_i2c_configured = True

	async def _i2c_request(
			self,
			address:int,
			register:Optional[int] = None,
			data:tuple=(),
			number_of_bytes:Optional[int] = None,
			mode:int=FirmataConstants.I2C_MODE_WRITE,
			auto_restart:bool=False):
		if not self.is_i2c_configured:
			await self.i2c_config()
		preamble = [address, mode]
		if register is not None:
			preamble = preamble + to_7bit(register)
		if number_of_bytes is not None:
			preamble = preamble + to_7bit(number_of_bytes)
		to_send = preamble + sum([to_7bit(n) for n in data],[])
		await self._firmata_sysex_command(FirmataConstants.I2C_REQUEST, to_send )
	
	async def i2c_read(self, address:int, register: int, number_of_bytes:int):
		await self._i2c_request(
			address,
			register=register,
			number_of_bytes=number_of_bytes,
			mode=FirmataConstants.I2C_MODE_READ_ONCE)

	async def i2c_read_continous(self, address:int, register:int, number_of_bytes:int):
		await self._i2c_request(
			address,
			register=register,
			number_of_bytes=number_of_bytes,
			mode=FirmataConstants.I2C_MODE_READ_CONT)

	async def i2c_read_stop(self, address:int, register:int):
		data = (register,)
		await self._i2c_request(address, register=register, mode=FirmataConstants.I2C_MODE_READ_STOP)

	async def i2c_write(self, address: int, data:tuple):
		await self._i2c_request(address, data=data)

	async def _i2c_event_handler(self, sysex):
		address = sysex['addr']
		register = sysex['reg']
		data = sysex['data']
		try:
			await self.callbacks.handle_event(address, FirmataConstants.I2C_REPLY, register=register, value=data)
		except:
			logger.info(f"No handler registered for I2C_REPLAY for address {address}")
			pass

	# Servo operations
	# Set up a pin for servo operation, including optionally taking care of setting the pin mode
	async def servo_config(self, pin:int, min_pulse:int=544, max_pulse:int=2400, set_pin_mode:bool=False):
		servo_config = [pin] + to_7bit(min_pulse) + to_7bit(max_pulse)
		await self._firmata_sysex_command(FirmataConstants.SERVO_CONFIG, servo_config)
		if set_pin_mode:
			await self.set_pin_mode(pin, FirmataConstants.PIN_MODE_SERVO)

	# as alias for the standard analog message method
	async def servo_write(self, pin:int, position:int):
		await self.pwm_write(pin, position)

	# Serial/UART operations
	# Set up a uart
	async def _serial_request(
			self,
			port:int,
			data:tuple=(),
			mode:int=FirmataConstants.SERIAL_WRITE
	):
		operation = [mode & port]
		to_send = operation + sum([to_7bit(n) for n in data],[])
		await self._firmata_sysex_command(FirmataConstants.I2C_REQUEST, to_send)

	async def serial_config(self, port:int, baud:int, rxPin:Optional[int], txPin:Optional[int]):
		# Break the baud value into three 7-bit bytes
		# rxPin and txPin are optional in the spec, but to keep things simple, we'll always send them
		to_send = tuple(baud_to_7bit(baud) + [rxPin, txPin])
		await self._serial_request(port, mode=FirmataConstants.SERIAL_CONFIG, data=to_send)

	async def serial_write(self, port:int, data:tuple=()):
		await self._serial_request(port, data)

	# request read from the serial port, which will trigger a SERIAL_REPLY
	async def serial_read(self, port:int, max_bytes:int=0, serial_read_mode:int=FirmataConstants.SERIAL_READ_CONTIUOUSLY):
		to_send = tuple([serial_read_mode] + to_7bit(max_bytes))
		await self._serial_request(port, mode=FirmataConstants.SERIAL_READ, data=to_send)

	async def serial_close(self, port:int):
		await self._serial_request(port, mode=FirmataConstants.SERIAL_CLOSE)

	async def serial_flush(self, port:int):
		await self._serial_request(port, mode=FirmataConstants.SERIAL_FLUSH)

	# switch the software serial port
	async def serial_listen(self, port:int):
		await self._serial_request(port, mode=FirmataConstants.SERIAL_LISTEN)

	# System variables
	# TO DO: implement system variables support (https://github.com/firmata/protocol/blob/master/system-variables.md)
	async def _system_variable_request(
			self,
			operation:int=FirmataConstants.SYSTEM_VARIABLE_QUERY,
			variable_id:int=0x00,
			pin:int=0x7F,
			value:Optional[int]=0x00,
	):
		data_type = 0x01 # assume the data type is always a single Int32 (0x01
		status = 0x00 # status is irrelevant (0x00) in a request, but needs to be padded out
		command = [operation, data_type, status] + to_7bit(variable_id) + [pin, value]
		await self._firmata_sysex_command(FirmataConstants.SYSTEM_VARIABLES, command)

	async def set_system_variable(self, variable_id:int, value:int, pin:int):
		await self._system_variable_request(
			operation=FirmataConstants.SYSTEM_VARIABLE_SET,
			variable_id=variable_id,
			value=value,
			pin=pin
		)

	async def query_system_variable(self, variable_id:int, pin:int):
		await self._system_variable_request(
			variable_id=variable_id,
			pin=pin
		)

