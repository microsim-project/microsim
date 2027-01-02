/* The functions of the boot ROM that the stand-in of `rom.c` leaves to a fault.
 *
 * Each is at an address of its own, where a fetch stops the run with its name:
 * `../src/rom.rs` has the same list, in the same order. */
#define UNMODELLED(n) ((void *)(0x1301F001u + 4u * (n)))

#define RUN_BOOTLOADER UNMODELLED(0)
#define FFR_LOCK_ALL UNMODELLED(1)
#define FFR_KEYSTORE_GET_AC UNMODELLED(2)
#define FFR_KEYSTORE_GET_KC UNMODELLED(3)
#define KB_INIT UNMODELLED(4)
#define KB_DEINIT UNMODELLED(5)
#define KB_EXECUTE UNMODELLED(6)
#define SKBOOT_AUTHENTICATE UNMODELLED(7)
#define SKBOOT_HASHCRYPT_IRQ_HANDLER UNMODELLED(8)

/* What the manual does not say a function does, or what has no model. */
#define OTHER_PROPERTY UNMODELLED(9)
#define EMPTY_RANGE UNMODELLED(10)
#define UNALIGNED_READ UNMODELLED(11)
#define PROTECTED_RANGE UNMODELLED(12)
#define SEAL UNMODELLED(13)
#define PAST_PAGE UNMODELLED(14)
#define NO_INFIELD_PAGE UNMODELLED(15)
#define POWER_CYCLE_CPU_AND_FLASH UNMODELLED(16)

/* Where `set_lowpower_mode` hands its words to `../src/power.rs`, which NXP's ROM
 * writes to the registers of the sleep controller. The manual has none of them. */
#define LOW_POWER ((volatile uint32_t *)0x1301F800u)
