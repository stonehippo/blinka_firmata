'''
Retrieve and print out Firmata's protocol and firmware versions, a table of capabilities,
and (if available) the analog pin names.

This example assumes ConfigurableFirmata, at the default baud of 115,200bps. If using
StandardFirmata, either set the connection to 57,600bps, or change the speed in the
firmware when you upload it (which I recommend to improve performance).
'''
import asyncio
from blinka_firmata.firmata import Firmata
from blinka_firmata.firmata_constants import FirmataConstants

# For StandardFirmata, use 57600
# BOARD_SPEED = 57600
BOARD_SPEED = 115200


# Automatically detect and connect to a Firmata device
async def main():
	board = Firmata(baud=BOARD_SPEED)
	try:
		await board.connect()

		print(f"Firmware: {board.firmata_firmware}")
		print(f"Firmata Protocol: {board.firmata_protocol}")

		# pretty print the capability map of the device
		print("\nBoard Capability Map")
		print("--------------------")
		print("pin # \tcapabilities")
		print("======\t============\n")
		for pin in board.readable_capability_map:
			print(pin, "\t", board.readable_capability_map[pin])
		
		print("")

		# pretty print out the analog map
		print("\nAnalog Pin Map")
		print("--------------")
		print("pin # \tIs Analog?\tAnalog Pin Name")
		print("======\t==========\t===============\n")
		if board.analog_map is not None:
			for pin_number in range(0, len(board.analog_map)):
				if board.analog_map[pin_number] == 127:
					is_analog = False
					pin_name = "-"
				else:
					is_analog = True
					pin_name = f"A{board.analog_map[pin_number]}"
				print(f"pin_{pin_number}\t{is_analog}\t\t{pin_name}")
		else:
			print("This Firmata does not have Analog support enabled")

		print("")

		await board.disconnect()
	except:
		print("Could not connect to get Firmata info")


if __name__ == "__main__":
	asyncio.run(main())