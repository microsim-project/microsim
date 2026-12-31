/* The functions of the boot ROM that the stand-in of `rom.c` leaves to a fault.
 *
 * Each is at an address of its own, where a fetch stops the run with its name:
 * `../src/rom.rs` has the same list, in the same order. */
#define UNMODELLED(n) ((void *)(0x1301F001u + 4u * (n)))

#define RUN_BOOTLOADER UNMODELLED(0)
#define FFR_INIT UNMODELLED(1)
#define FFR_LOCK_ALL UNMODELLED(2)
#define FFR_CUST_FACTORY_PAGE_WRITE UNMODELLED(3)
#define FFR_GET_UUID UNMODELLED(4)
#define FFR_GET_CUSTOMER_DATA UNMODELLED(5)
#define FFR_KEYSTORE_WRITE UNMODELLED(6)
#define FFR_KEYSTORE_GET_AC UNMODELLED(7)
#define FFR_KEYSTORE_GET_KC UNMODELLED(8)
#define FFR_INFIELD_PAGE_WRITE UNMODELLED(9)
#define FFR_GET_CUSTOMER_INFIELD_DATA UNMODELLED(10)
#define KB_INIT UNMODELLED(11)
#define KB_DEINIT UNMODELLED(12)
#define KB_EXECUTE UNMODELLED(13)
#define SKBOOT_AUTHENTICATE UNMODELLED(14)
#define SKBOOT_HASHCRYPT_IRQ_HANDLER UNMODELLED(15)

/* What the manual does not say a function does. */
#define OTHER_PROPERTY UNMODELLED(16)
#define EMPTY_RANGE UNMODELLED(17)
#define UNALIGNED_READ UNMODELLED(18)
