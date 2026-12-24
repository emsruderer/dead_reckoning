import time
from datetime import datetime, timezone
import serial

# --- INSTELLINGEN ---
SERIAL_PORT = "/dev/ttyACM0" # LC29H(AA) USB virtual COM port
BAUDRATE = 115200

# Merkle Tree Root (256-bit hex opgesplitst in twee delen van 32 hex-tekens)
MERKLE_PART1 = "832E15EDE55655EAC6E399A539477B7C"
MERKLE_PART2 = "034CCE24C3C93FFC904ACD9BF842F04E"

# Public Key (Key ID + 33-byte hex opgesplitst in delen van max. 32 hex-tekens)
PUBKEY_ID = 2
PUBKEY_TYPE = 1 # 1 = ECDSA P-256
PUBKEY_LEN = 33
PUBKEY_PART1 = "02219204B5CA6C46B623EEED6CDD2CDD"
PUBKEY_PART2 = "B1F7D6A7532767E5B8DA0DE1EBD695FC"
PUBKEY_PART3 = "99"

# Huidig aantal schrikkelseconden (UTC vs GPS-tijd, momenteel 18)
LEAP_SECONDS = 18
TIME_ACCURACY_SEC = 3 # Geschatte tijdsafwijking in seconden (< 15s = Fast MAC)


def build_nmea(payload: str) -> bytes:
	"""Voegt '$' en de verplichte XOR-checksum + CRLF toe."""
	checksum = 0
	for char in payload:
		checksum ^= ord(char)
	sentence = f"${payload}*{checksum:02X}\r\n"
	return sentence.encode("ascii")


def send_and_wait(ser: serial.Serial, payload: str, expected_ack: str, timeout: float = 2.0):
	"""Stuurt een commando en wacht op de verwachte OK-bevestiging."""
	cmd = build_nmea(payload)
	print(f"TX -> {cmd.decode().strip()}")
	ser.write(cmd)

	deadline = time.time() + timeout
	while time.time() < deadline:
		line = ser.readline().decode("ascii", errors="ignore").strip()
		if line:
			if expected_ack in line:
				print(f"RX <- {line}\n")
				return True
			elif "ERROR" in line:
				print(f"FOUT <- {line}\n")
				return False
	print(f"WAARSCHUWING: Geen bevestiging ({expected_ack}) ontvangen.\n")
	return False


def restart_and_wait(ser: serial.Serial, timeout: float = 30.0):
	"""Send the AA-supported system reset and wait for NMEA output after reboot."""
	ser.reset_input_buffer()
	cmd = build_nmea("PQTMSRR")
	print(f"TX -> {cmd.decode().strip()}")
	ser.write(cmd)

	deadline = time.time() + timeout
	while time.time() < deadline:
		line = ser.readline().decode("ascii", errors="ignore").strip()
		if "PQTMSRR,ERROR" in line:
			print(f"FOUT <- {line}\n")
			return False
		if line.startswith("$G") and "*" in line:
			print(f"RX <- {line}\n")
			return True
	print("WAARSCHUWING: Geen NMEA ontvangen na de herstart.\n")
	return False


def main():
	with serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.5) as ser:
		time.sleep(0.5)
		ser.reset_input_buffer()
		# 1. Schakel OSNMA in
		commands = [
			("PQTMCFGNMA,W,1,0,0,0,0,0", "$PQTMCFGNMA,OK"),
		]

		# 2. Stel Merkle Tree Root in (PQTMCFGNMAPAR is voor de LC29H-AA)
		merkle_root = MERKLE_PART1 + MERKLE_PART2
		merkle_cmd = f"PQTMCFGNMAPAR,W,0,2,0,4,0,256,{merkle_root}"
		commands.append((merkle_cmd, "$PQTMCFGNMAPAR,OK,0,2"))

		# 3. Stel Public Key in
		public_key = PUBKEY_PART1 + PUBKEY_PART2 + PUBKEY_PART3
		pubkey_cmd = f"PQTMCFGNMAPAR,W,0,1,{PUBKEY_ID},{PUBKEY_TYPE},{PUBKEY_LEN},{public_key}"
		commands.append((pubkey_cmd, "$PQTMCFGNMAPAR,OK,0,1"))

		# 4. Zet OSNMA-statusberichten aan (PQTMNMASTATUS, AMC en ASA)
		commands.extend([
			("PQTMCFGMSGRATE,W,PQTMNMASTATUS,1,1", "$PQTMCFGMSGRATE,OK"),
			("PQTMCFGMSGRATE,W,AMC,1", "$PQTMCFGMSGRATE,OK"),
			("PQTMCFGMSGRATE,W,ASA,1", "$PQTMCFGMSGRATE,OK"),
		])
		for command, acknowledgement in commands:
			if not send_and_wait(ser, command, acknowledgement):
				raise RuntimeError(f"Command failed: {command}")

		# 5. Sla instellingen op en voer de LC29H-AA systeemherstart uit
		if not send_and_wait(ser, "PQTMSAVEPAR", "$PQTMSAVEPAR,OK"):
			raise RuntimeError("Could not save OSNMA configuration")
		if not restart_and_wait(ser):
			raise RuntimeError("Could not confirm LC29H restart")

		# 6. Stuur de actuele UTC-tijd na de herstart (verplicht voor OSNMA)
		now = datetime.now(timezone.utc)
		time_cmd = (
			f"PQTMNMATIMESYNC,W,{now.year:04d},{now.month:02d},{now.day:02d},"
			f"{now.hour:02d},{now.minute:02d},{now.second:02d},"
			f"{LEAP_SECONDS},{TIME_ACCURACY_SEC}"
		)
		if not send_and_wait(ser, time_cmd, "$PQTMNMATIMESYNC,OK"):
			raise RuntimeError("Could not set the OSNMA UTC reference time")

		print("Configuratie voltooid! Wachten op OSNMA-authenticatie (30-90 sec)...")
		while True:
			line = ser.readline().decode("ascii", errors="ignore").strip()
			if line.startswith(("$PQTMNMASTATUS", "$GNAMC", "$GNASA")):
				print(line)


if __name__ == "__main__":
	main()
