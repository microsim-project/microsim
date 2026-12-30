//! Microchip's simulator cores for the ATmega168P, the ATmega2560, the
//! ATtiny24A, 44A and 84A and the ATtiny2313A and 4313, as references to
//! compare Microsim against.
//!
//! The cores are `libatmega168p.so` and `libatmega256.so` from Microchip's
//! ATmega_DFP pack and `libattiny84a.so` and `libattiny4313.so` from its
//! ATtiny_DFP pack, in the `resources` submodule. The second models the
//! ATmega1280, 2560 and 2561, by the name it is given, the third the first
//! three ATtiny and the fourth the other two. Each is a Verilator or Carbon
//! model, compiled from Microchip's hardware description of the chip,
//! with a debugger's interface around it. They ship without a header. What this
//! crate calls was worked out from the 168P's library's exported symbols and
//! its machine code, and checked by running programs on it.
//!
//! The core's pins are not connected in this build: its pin map is empty.
//! Inputs have to be written into the PINx registers, and outputs read from
//! the registers.
//!
//! Only on Linux on x86-64, the one platform the pack has the core for.
#![cfg(all(target_os = "linux", target_arch = "x86_64"))]
#![expect(unsafe_code, reason = "the core is a C library, loaded and called through FFI")]

use std::ffi::{CStr, CString, c_char, c_int, c_void};
use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, OnceLock, PoisonError};

#[link(name = "dl")]
unsafe extern "C" {
    fn dlopen(filename: *const c_char, flags: c_int) -> *mut c_void;
    fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    fn dlerror() -> *const c_char;
}

const RTLD_NOW: c_int = 2;

/// Where the packs are, from this crate's directory.
const DIR: &str = "../../resources/microchip";

/// A core of a pack.
struct Core {
    /// The library, in [`DIR`].
    library: &'static str,
    /// A library to load first, in [`DIR`].
    after: Option<&'static str>,
    /// The devices it models.
    devices: &'static [&'static str],
    /// The mangled names of its model's methods: reset, step, getPC,
    /// getCycleCounter, peekMemoryByte and pokeMemoryByte.
    methods: [&'static str; 6],
}

/// The methods of a Carbon model.
const CARBON: [&str; 6] = [
    "_ZN12Model_carbon5resetE9ResetType",
    "_ZN12Model_carbon4stepEm",
    "_ZN12Model_carbon5getPCEv",
    "_ZN12Model_carbon15getCycleCounterEv",
    "_ZN12Model_carbon14peekMemoryByteEj7Segment",
    "_ZN12Model_carbon14pokeMemoryByteEjj7Segment",
];

const ATMEGA256: &str = "ATmega_DFP/simulator/linux64/libatmega256.so";

/// The cores. The ATmega168P's is a Verilator model and the others are Carbon
/// models, with the same methods on classes of their own.
///
/// A Carbon model needs `libcarbon5.so`, which has no SONAME, from beside
/// it. As shipped, its RPATH names a directory on Microchip's build machine.
/// The copy of the ATmega2560's in `resources` has it patched to `$ORIGIN`. The
/// ATtiny's have not: they take the `libcarbon5.so` that the ATmega2560's has
/// loaded, which is the same file.
const CORES: [Core; 4] = [
    Core {
        library: "ATmega_DFP/simulator/linux64/libatmega168p.so",
        after: None,
        devices: &["ATmega168P"],
        methods: [
            "_ZN15Model_verilator5resetE9ResetType",
            "_ZN15Model_verilator4stepEm",
            "_ZN15Model_verilator5getPCEv",
            "_ZN15Model_verilator15getCycleCounterEv",
            "_ZN15Model_verilator14peekMemoryByteEj7Segment",
            "_ZN15Model_verilator14pokeMemoryByteEjj7Segment",
        ],
    },
    Core { library: ATMEGA256, after: None, devices: &["ATmega2560"], methods: CARBON },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattiny84a.so",
        after: Some(ATMEGA256),
        devices: &["ATtiny24A", "ATtiny44A", "ATtiny84A"],
        methods: CARBON,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattiny4313.so",
        after: Some(ATMEGA256),
        devices: &["ATtiny2313A", "ATtiny4313"],
        methods: CARBON,
    },
];

/// A `Model_verilator*` or `Model_carbon*`, the object the core's C++
/// methods take as their first argument.
type This = *mut c_void;

/// The core's functions. The C++ methods are called by their mangled
/// names, which is how a C++ compiler calls them on this platform.
struct Functions {
    /// `model_ctor(device, error)`: a model, or null with `error` filled
    /// in. The Carbon core takes the device alone, and ignores `error`.
    ctor: unsafe extern "C" fn(*const c_char, *mut u8) -> This,
    dtor: unsafe extern "C" fn(This),
    reset: unsafe extern "C" fn(This, c_int) -> c_int,
    step: unsafe extern "C" fn(This, u64) -> c_int,
    /// The PC in bytes.
    pc: unsafe extern "C" fn(This) -> u32,
    cycles: unsafe extern "C" fn(This) -> u64,
    peek: unsafe extern "C" fn(This, u32, c_int) -> u32,
    poke: unsafe extern "C" fn(This, u32, u32, c_int),
}

/// Why the core could not be used.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The library could not be loaded.
    Load { path: PathBuf, why: String },
    /// The library lacks a function this crate calls.
    Missing(&'static str),
    /// No core models the device, or the core would not make a model of
    /// it.
    Device(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Load { path, why } => write!(
                f,
                "cannot load {}: {why}. Fetch it with `git submodule update --init resources`",
                path.display()
            ),
            Error::Missing(symbol) => write!(f, "the core has no function {symbol}"),
            Error::Device(device) => write!(f, "the core cannot model {device}"),
        }
    }
}

impl std::error::Error for Error {}

/// Load the core that models `device` once. It stays loaded until the
/// process ends.
fn functions(device: &str) -> Result<&'static Functions, Error> {
    static LOADED: [OnceLock<Result<Functions, Error>>; CORES.len()] =
        [const { OnceLock::new() }; CORES.len()];
    let Some(index) = CORES.iter().position(|core| core.devices.contains(&device)) else {
        return Err(Error::Device(device.to_owned()));
    };
    LOADED[index].get_or_init(|| load(&CORES[index])).as_ref().map_err(Clone::clone)
}

/// Load the library `name` from [`DIR`].
fn open(name: &str) -> Result<*mut c_void, Error> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(DIR).join(name);
    let c_path = CString::new(path.as_os_str().as_encoded_bytes()).expect("no NUL in the path");
    // SAFETY: dlopen takes a NUL-terminated path. Loading runs the
    // library's initialisers, which set up its C++ runtime state.
    let handle = unsafe { dlopen(c_path.as_ptr(), RTLD_NOW) };
    if handle.is_null() {
        // SAFETY: after a failed dlopen, dlerror returns a message.
        let why = unsafe { CStr::from_ptr(dlerror()) }.to_string_lossy().into_owned();
        return Err(Error::Load { path, why });
    }
    Ok(handle)
}

fn load(core: &Core) -> Result<Functions, Error> {
    if let Some(library) = core.after {
        open(library)?;
    }
    let handle = open(core.library)?;
    let symbol = |name: &'static str| {
        let c_name = CString::new(name).expect("no NUL in a symbol");
        // SAFETY: handle is a loaded library and c_name is NUL-terminated.
        let address = unsafe { dlsym(handle, c_name.as_ptr()) };
        if address.is_null() { Err(Error::Missing(name)) } else { Ok(address) }
    };
    /// A function pointer of type `F` to `address`.
    ///
    /// # Safety
    ///
    /// `address` must be a function with the signature `F`.
    unsafe fn function<F: Copy>(address: *mut c_void) -> F {
        assert_eq!(size_of::<F>(), size_of::<*mut c_void>(), "F is a function pointer");
        // SAFETY: F is a function pointer, as large as a data pointer, and
        // the caller vouches for its signature.
        unsafe { std::mem::transmute_copy::<*mut c_void, F>(&address) }
    }
    // SAFETY: each symbol is a function with the signature given, as the
    // C++ name of a method says (with `this` first) and as the machine
    // code shows for the return values.
    unsafe {
        Ok(Functions {
            ctor: function(symbol("model_ctor")?),
            dtor: function(symbol("model_dtor")?),
            reset: function(symbol(core.methods[0])?),
            step: function(symbol(core.methods[1])?),
            pc: function(symbol(core.methods[2])?),
            cycles: function(symbol(core.methods[3])?),
            peek: function(symbol(core.methods[4])?),
            poke: function(symbol(core.methods[5])?),
        })
    }
}

/// A memory of the chip, as the core numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Space {
    /// Program memory, by byte address.
    Flash = 0,
    /// The data space: the CPU registers, the I/O registers and SRAM.
    Data = 1,
    Eeprom = 2,
}

/// One model of the chip.
///
/// A core keeps state in globals as well as in the model (Verilator's
/// scopes), so only one model exists at a time, of either core: making a
/// second one waits until the first is dropped.
pub struct Model {
    this: This,
    functions: &'static Functions,
    _only_one: MutexGuard<'static, ()>,
}

impl Model {
    /// A model of an ATmega168P, held in reset until [`Model::reset`].
    pub fn atmega168p() -> Result<Model, Error> {
        Model::new("ATmega168P")
    }

    /// A model of an ATmega2560, held in reset until [`Model::reset`].
    pub fn atmega2560() -> Result<Model, Error> {
        Model::new("ATmega2560")
    }

    /// A model of an ATtiny24A, held in reset until [`Model::reset`].
    pub fn attiny24a() -> Result<Model, Error> {
        Model::new("ATtiny24A")
    }

    /// A model of an ATtiny44A, held in reset until [`Model::reset`].
    pub fn attiny44a() -> Result<Model, Error> {
        Model::new("ATtiny44A")
    }

    /// A model of an ATtiny84A, held in reset until [`Model::reset`].
    pub fn attiny84a() -> Result<Model, Error> {
        Model::new("ATtiny84A")
    }

    /// A model of an ATtiny2313A, held in reset until [`Model::reset`].
    pub fn attiny2313a() -> Result<Model, Error> {
        Model::new("ATtiny2313A")
    }

    /// A model of an ATtiny4313, held in reset until [`Model::reset`].
    pub fn attiny4313() -> Result<Model, Error> {
        Model::new("ATtiny4313")
    }

    /// A model of one of the devices the cores cover.
    pub fn new(device: &str) -> Result<Model, Error> {
        static ONLY_ONE: Mutex<()> = Mutex::new(());
        let functions = functions(device)?;
        // A test that panics while it holds a model leaves nothing broken
        // behind: the model is dropped with it.
        let only_one = ONLY_ONE.lock().unwrap_or_else(PoisonError::into_inner);
        let c_device = CString::new(device).map_err(|_| Error::Device(device.to_owned()))?;
        // The error information model_ctor fills in. Its layout is not
        // known, only that it is written up to 0x448 bytes in.
        let mut error = [0u8; 0x800];
        // SAFETY: model_ctor takes a NUL-terminated name and a buffer.
        let this = unsafe { (functions.ctor)(c_device.as_ptr(), error.as_mut_ptr()) };
        if this.is_null() {
            return Err(Error::Device(device.to_owned()));
        }
        Ok(Model { this, functions, _only_one: only_one })
    }

    /// Reset the chip, as at power-on: the program starts at address 0.
    pub fn reset(&mut self) {
        // SAFETY: this is a live model. Reset type 0 starts the program at
        // 0 with SP at the end of SRAM, and leaves PORF alone set in MCUSR.
        unsafe { (self.functions.reset)(self.this, 0) };
    }

    /// Reset the chip as a low level on its RESET pin does: the program
    /// starts at address 0, and MCUSR has EXTRF set as well.
    pub fn external_reset(&mut self) {
        // SAFETY: this is a live model. Reset type 1 sets EXTRF and keeps
        // the other flags.
        unsafe { (self.functions.reset)(self.this, 1) };
    }

    /// Execute one instruction.
    pub fn step(&mut self) {
        // SAFETY: this is a live model.
        unsafe { (self.functions.step)(self.this, 1) };
    }

    /// The program counter, as a word address.
    pub fn pc(&self) -> u32 {
        // SAFETY: this is a live model.
        unsafe { (self.functions.pc)(self.this) / 2 }
    }

    /// The cycle counter. It reads 1 after a reset.
    pub fn cycles(&self) -> u64 {
        // SAFETY: this is a live model.
        unsafe { (self.functions.cycles)(self.this) }
    }

    /// Read a byte as the debugger does.
    pub fn peek(&self, space: Space, addr: u32) -> u8 {
        // SAFETY: this is a live model. An address outside the space
        // reads as 0.
        unsafe { (self.functions.peek)(self.this, addr, space as c_int) as u8 }
    }

    /// Write a byte as the debugger does.
    pub fn poke(&mut self, space: Space, addr: u32, value: u8) {
        // SAFETY: this is a live model. A write outside the space is
        // ignored.
        unsafe { (self.functions.poke)(self.this, addr, u32::from(value), space as c_int) };
    }

    /// Write bytes into flash from a byte address.
    pub fn flash_load(&mut self, addr: u32, bytes: &[u8]) {
        for (byte_addr, &byte) in (addr..).zip(bytes) {
            self.poke(Space::Flash, byte_addr, byte);
        }
    }

    pub fn sp(&self) -> u16 {
        u16::from_le_bytes([self.peek(Space::Data, 0x5D), self.peek(Space::Data, 0x5E)])
    }

    pub fn sreg(&self) -> u8 {
        self.peek(Space::Data, 0x5F)
    }

    /// The CPU registers r0 to r31.
    pub fn registers(&self) -> [u8; 32] {
        std::array::from_fn(|r| self.peek(Space::Data, r as u32))
    }
}

impl Drop for Model {
    fn drop(&mut self) {
        // SAFETY: this is a live model, and is not used again.
        unsafe { (self.functions.dtor)(self.this) };
    }
}

#[cfg(test)]
mod tests;
