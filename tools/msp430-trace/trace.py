# Single-step an ELF file on GDB's MSP430 simulator, the one msp430-elf-run
# runs, and write the CPU state after every instruction to stdout, for
# comparison against Microsim. Run by msp430-trace, next to this file:
#
#   msp430-elf-gdb -nx -batch -x trace.py --args <program.elf> <steps>
#
# The simulator gets memory from 0 to 0FFFFh, and starts at the ELF file's
# entry point. It counts no cycles. The run ends before a jump to itself,
# 3FFFh: GDB ends without a word when it steps one in the simulator.
#
# Output is text, one record per line, numbers in hexadecimal:
#   step PC SP SR R3 R4 .. R15    after an instruction
#   stop PC MESSAGE               when the simulator stops the run instead
#   ram ADDR B0 .. B15            0200h to 3FFFh after the last step,
#                                 16 bytes a line

import gdb

RAM_START = 0x0200
RAM_END = 0x4000
REGISTERS = ["pc", "sp", "sr", "cg"] + ["r%d" % n for n in range(4, 16)]


def value(name):
    return int(gdb.parse_and_eval("$" + name)) & 0xFFFFF


def main():
    steps = int(gdb.parameter("args"))
    gdb.execute("target sim --memory-region 0,0x10000", to_string=True)
    gdb.execute("load", to_string=True)
    gdb.execute("starti", to_string=True)
    for _ in range(steps):
        pc = value("pc")
        word = gdb.selected_inferior().read_memory(pc, 2).tobytes()
        if word == b"\xff\x3f":
            break
        try:
            gdb.execute("stepi", to_string=True)
            fields = ["%x" % value(name) for name in REGISTERS]
        except gdb.error as error:
            print("stop %x %s" % (value("pc"), str(error).replace("\n", " ")))
            break
        print("step " + " ".join(fields))
    memory = gdb.selected_inferior().read_memory(RAM_START, RAM_END - RAM_START).tobytes()
    for offset in range(0, len(memory), 16):
        line = " ".join("%02x" % byte for byte in memory[offset : offset + 16])
        print("ram %x %s" % (RAM_START + offset, line))


main()
