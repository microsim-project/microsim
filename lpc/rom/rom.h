/* The functions of the boot ROM that the stand-in of `rom.c` leaves to a fault.
 *
 * Each is at an address of its own, where a fetch stops the run with its name:
 * `../src/rom.rs` has the same list, in the same order. */
#define UNMODELLED(n) ((void *)(0x1301F001u + 4u * (n)))

#define RUN_BOOTLOADER UNMODELLED(0)
#define FFR_LOCK_ALL UNMODELLED(1)
#define FFR_KEYSTORE_GET_AC UNMODELLED(2)
#define FFR_KEYSTORE_GET_KC UNMODELLED(3)
#define FFR_INFIELD_PAGE_WRITE UNMODELLED(4)
#define KB_INIT UNMODELLED(5)
#define KB_DEINIT UNMODELLED(6)
#define KB_EXECUTE UNMODELLED(7)
#define SKBOOT_AUTHENTICATE UNMODELLED(8)
#define SKBOOT_HASHCRYPT_IRQ_HANDLER UNMODELLED(9)

/* What the manual does not say a function does, or what has no model. */
#define OTHER_PROPERTY UNMODELLED(10)
#define EMPTY_RANGE UNMODELLED(11)
#define UNALIGNED_READ UNMODELLED(12)
#define PROTECTED_RANGE UNMODELLED(13)
#define SEAL UNMODELLED(14)
#define PAST_PAGE UNMODELLED(15)
#define NO_INFIELD_PAGE UNMODELLED(16)
