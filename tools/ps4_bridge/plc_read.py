# Read-only: Modbus function 3, one holding register at a time (block reads fail on this PLC)
import time
from pymodbus.client.sync import ModbusTcpClient
c = ModbusTcpClient('85.85.85.24', port=502, timeout=1)
c.connect()
out = []
for r in range(0, 111):
    rr = c.read_holding_registers(r, 1, unit=1)
    out.append('%d=%s' % (r, 'x' if rr.isError() else rr.registers[0]))
c.close()
print(time.strftime('%H:%M:%S'), ' '.join(out))
