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

Adapted from FirmataConstants.h from the Arduino Firmata library.

https:#github.com/firmata/arduino/blob/main/FirmataConstants.h
'''

class FirmataConstants:
	# message command bytes (128-255/0x80-0xFF)
	DIGITAL_MESSAGE =         0x90 # send data for a digital port (collection of 8 pins)
	ANALOG_MESSAGE =          0xE0 # send data for an analog pin (or PWM)
	REPORT_ANALOG =           0xC0 # enable analog input by pin #
	REPORT_DIGITAL =          0xD0 # enable digital input by port pair
	
	SET_PIN_MODE =            0xF4 # set a pin to INPUT/OUTPUT/PWM/etc
	SET_DIGITAL_PIN_VALUE =   0xF5 # set value of an individual digital pin
	
	REPORT_VERSION =          0xF9 # report protocol version
	SYSTEM_RESET =            0xFF # reset from MIDI
	
	START_SYSEX =             0xF0 # start a MIDI Sysex message
	END_SYSEX =               0xF7 # end a MIDI Sysex message

	# extended command set using sysex (0-127/0x00-0x7F)
	# 0x00-0x0F reserved for user-defined commands
	SERIAL_DATA =             0x60 # communicate with serial devices, including other boards
	ENCODER_DATA =            0x61 # reply with encoders current positions
	ACCELSTEPPER_DATA =       0x62 # control a stepper motor
	REPORT_DIGITAL_PIN =      0x63 # (reserved; proposed)
	EXTENDED_REPORT_ANALOG =  0x64 # Enable reporting analog channels > 15. 
	REPORT_FEATURES =         0x65 # (reserved; proposed)
	SYSTEM_VARIABLES =        0x66 # System Variable Set/Query  (protocol version 2.7)
	SPI_DATA =                0x68 # SPI commands start with this byte
	SERVO_CONFIG =            0x70 # set max angle, minPulse, maxPulse, freq
	STRING_DATA =             0x71 # a string message with 14-bits per char
	STEPPER_DATA =            0x72 # control a stepper motor
	ONEWIRE_DATA =            0x73 # send an OneWire read/write/reset/select/skip/search request
	SHIFT_DATA =              0x75 # a bitstream to/from a shift register
	I2C_REQUEST =             0x76 # send an I2C read/write request
	I2C_REPLY =               0x77 # a reply to an I2C read request
	I2C_CONFIG =              0x78 # config I2C settings such as delay times and power pins
	REPORT_FIRMWARE =         0x79 # report name and version of the firmware
	EXTENDED_ANALOG =         0x6F # analog write (PWM, Servo, etc) to any pin
	PIN_STATE_QUERY =         0x6D # ask for a pin's current mode and value
	PIN_STATE_RESPONSE =      0x6E # reply with pin's current mode and value
	CAPABILITY_QUERY =        0x6B # ask for supported modes and resolution of all pins
	CAPABILITY_RESPONSE =     0x6C # reply with supported modes and resolution
	ANALOG_MAPPING_QUERY =    0x69 # ask for mapping of analog to pin numbers
	ANALOG_MAPPING_RESPONSE = 0x6A # reply with mapping info
	SAMPLING_INTERVAL =       0x7A # set the poll rate of the main loop (also used for sampling interval query response)
	SCHEDULER_DATA =          0x7B # send a createtask/deletetask/addtotask/schedule/querytasks/querytask request to the scheduler
	SAMPLING_INTERVAL_QUERY = 0x7C # request the current sampling interval
	FREQUENCY_COMMAND =       0x7D # for measuring the frequency of a digital pin that supports it 
	SYSEX_NON_REALTIME =      0x7E # MIDI Reserved for non-realtime messages
	SYSEX_REALTIME =          0x7F # MIDI Reserved for realtime messages

	# pin modes
	PIN_MODE_INPUT =          0x00 # same as INPUT defined in Arduino.h
	PIN_MODE_OUTPUT =         0x01 # same as OUTPUT defined in Arduino.h
	PIN_MODE_ANALOG =         0x02 # analog pin in analogInput mode
	PIN_MODE_PWM =            0x03 # digital pin in PWM output mode
	PIN_MODE_SERVO =          0x04 # digital pin in Servo output mode
	PIN_MODE_SHIFT =          0x05 # shiftIn/shiftOut mode
	PIN_MODE_I2C =            0x06 # pin included in I2C setup
	PIN_MODE_ONEWIRE =        0x07 # pin configured for 1-wire
	PIN_MODE_STEPPER =        0x08 # pin configured for stepper motor
	PIN_MODE_ENCODER =        0x09 # pin configured for rotary encoders
	PIN_MODE_SERIAL =         0x0A # pin configured for serial communication
	PIN_MODE_PULLUP =         0x0B # enable internal pull-up resistor for pin
	PIN_MODE_IGNORE =         0x7F # pin configured to be ignored by digitalWrite and capabilityResponse
	# Extensions under development - from ConfigurableFirmata, included in Firmata 2.7.0
	PIN_MODE_SPI =            0x0C # pin configured for SPI
	PIN_MODE_SONAR =          0x0D # pin configured for HC-SR04
	PIN_MODE_TONE =           0x0E # pin configured for tone
	PIN_MODE_DHT =            0x0F # pin configured for DHT
	PIN_MODE_FREQUENCY =      0x10 # pin configured for frequency measurement

	# port ranges for digital and analog messages
	DIGITAL_MESSAGE_PORTS = range(DIGITAL_MESSAGE, DIGITAL_MESSAGE + 16)
	ANALOG_MESSAGE_PINS = range(ANALOG_MESSAGE, ANALOG_MESSAGE + 16)

	# I2C read/write modes
	I2C_MODE_WRITE =          0b00000000
	I2C_MODE_READ_ONCE =      0b00001000
	I2C_MODE_READ_CONT =      0b00010000
	I2C_MODE_READ_STOP =      0b00011000
	I2C_AUTO_TRANS_STOP =     0b00000000
	I2C_AUTO_TRANS_RESTART =  0b00000010

	# Serial port IDs
	# Up to 8 hardware UARTS are possible
	HW_SERIAL0 =              0x00 # not available if serial transport is being used
	HW_SERIAL1 =              0x01
	HW_SERIAL2 =              0x02
	HW_SERIAL3 =              0x03
	HW_SERIAL4 =              0x04
	HW_SERIAL5 =              0x05
	HW_SERIAL6 =              0x06
	HW_SERIAL7 =              0x07

	# pin capability values for hardware UARTs
	RES_RX0 =                 0x00
	RES_TX0 =                 0x01
	RES_RX1 =                 0x02
	RES_TX1 =                 0x03
	RES_RX2 =                 0x04
	RES_TX2 =                 0x05
	RES_RX3 =                 0x06
	RES_TX3 =                 0x07

	# Up to 8 software serial UARTS
	SW_SERIAL0 =              0x08
	SW_SERIAL1 =              0x09
	SW_SERIAL2 =              0x0A
	SW_SERIAL3 =              0x0B
	SW_SERIAL4 =              0x0C
	SW_SERIAL5 =              0x0D
	SW_SERIAL6 =              0x0E
	SW_SERIAL7 =              0x0F

	SERIAL_CONFIG =           0x10
	SERIAL_WRITE =            0x20
	SERIAL_READ =             0x30
	SERIAL_REPLY =            0x40
	SERIAL_CLOSE =            0x50
	SERIAL_FLUSH =            0x60
	SERIAL_LISTEN =           0x70

	SERIAL_READ_ONCE =        0x01
	SERIAL_READ_CONTIUOUSLY = 0x00

	# Frequency subcommands
	FREQUENCY_SUBCOMMAND_CLEAR = 0x00
	FREQUENCY_SUBCOMMAND_QUERY = 0x01
	FREQUENCY_SUBCOMMAND_REPORT = 0x02
	FREQUENCY_SUBCOMMAND_FILTER = 0x03

	# Frequency interrupt modes
	INTERRUPT_MODE_DISABLE =  0x00
	INTERRUPT_MODE_LOW =      0x01
	INTERRUPT_MODE_HIGH =     0x02
	INTERRUPT_MODE_RISING =   0x03
	INTERRUPT_MODE_FALLING =  0x04
	INTERRUPT_MODE_CHANGE =   0x05

	# System variable operations
	SYSTEM_VARIABLE_QUERY =   0x00
	SYSTEM_VARIABLE_SET =     0x01

	# System variable data types
	DATA_TYPE_SUCCESS =       0x00 # return on successful read or write
	DATA_TYPE_READ_ONLY =     0x01 # 
	DATA_TYPE_WRITE_ONLY =    0x02 
	DATA_TYPE_UNKNOWN =       0x03
	DATA_TYPE_VARIABLE_ID_UNKNOW = 0x04
	DATA_TYPE_ERROR=       0x05

	# System variable IDs
	VARIABLE_ID_FUNCTION_CHECK = 0x00
	VARIABLE_ID_MAX_LENGTH =     0x01
	VARIABLE_ID_BUFFER_SIZE =    0x02
	# NOTE: values 3-99 currently reserved
	VARIABLE_ID_ADC_BIT_DEPTH =  0x64
	VARIABLE_ID_PWM_FREQUENCY =  0x65
	VARIABLE_ID_ENTER_SLEEP_MODE = 0x66
	VARIABLE_ID_SET_SLEEP_WAKE_PIN = 0x67

	
