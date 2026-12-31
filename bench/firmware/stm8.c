// Calls the arithmetic program, then stops on a jump to itself, which the
// simulator reads as the end. SDCC's start-up code jumps to main, so main must
// not return.
int arith(void);

void main(void) {
    arith();
    for (;;) {}
}
