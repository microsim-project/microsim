//! Microchip's simulator cores for the ATmega168P, the ATmega2560, the
//! ATtiny24A, 44A and 84A, the ATtiny2313A and 4313, the ATtiny4, 5, 9 and 10,
//! the ATtiny20, the ATtiny40, the ATtiny102 and 104, the ATtiny202, 204,
//! 402, 404 and 406, the ATtiny212, 214, 412, 414 and 416, the ATtiny417,
//! 814, 816 and 817, the ATtiny804, 806, 807, 1604, 1606 and 1607, the
//! ATtiny1614, 1616 and 1617, the ATtiny3216 and 3217 and the ATtiny1624, 1626
//! and 1627, as references to compare Microsim against.
//!
//! The cores are `libatmega168p.so` and `libatmega256.so` from Microchip's
//! ATmega_DFP pack and `libattiny84a.so`, `libattiny4313.so`, `libattiny10.so`,
//! `libattiny20.so`, `libattiny40.so`, `libattinyp.so`, `libattinyxb.so`,
//! `libattinyxa.so`, `libattinyxf.so`, `libattinyxc.so`, `libattinyxd.so` and
//! `libattinyxh.so` from its ATtiny_DFP pack, in the `resources` submodule. The
//! second models the ATmega1280, 2560 and 2561, by the name it is given. Those
//! of the ATtiny are in the order above. Each is a Verilator or Carbon model,
//! compiled from Microchip's hardware description of the chip, with a
//! debugger's interface around it. They ship without a header. What this crate
//! calls was worked out from the exported symbols and the machine code of the
//! 168P's library and the ATtiny1614's, and checked by running programs on
//! them.
//!
//! The core's pins are not connected in this build: its pin map is empty.
//! Inputs have to be written into the PINx registers, and outputs read from
//! the registers.
//!
//! Only on Linux on x86-64, the one platform the pack has the core for.
#![cfg(all(target_os = "linux", target_arch = "x86_64"))]
#![expect(unsafe_code, reason = "the core is a C library, loaded and called through FFI")]

use std::ffi::{CStr, CString, c_char, c_int, c_uint, c_void};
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
    methods: Methods,
}

/// The mangled names of the methods of a core's model.
#[derive(Clone, Copy)]
enum Methods {
    /// Those of a model that is the chip: reset, step, getPC, getCycleCounter,
    /// peekMemoryByte and pokeMemoryByte.
    Chip([&'static str; 6]),
    /// Those of a model whose core is asked for its registers, as they are not
    /// in the data space: the model's reset and getCore, and the core's step,
    /// peekReg, pokeReg, readMemory and writeMemory.
    Core([&'static str; 7]),
}

/// The methods of a Carbon model.
const CARBON: Methods = Methods::Chip([
    "_ZN12Model_carbon5resetE9ResetType",
    "_ZN12Model_carbon4stepEm",
    "_ZN12Model_carbon5getPCEv",
    "_ZN12Model_carbon15getCycleCounterEv",
    "_ZN12Model_carbon14peekMemoryByteEj7Segment",
    "_ZN12Model_carbon14pokeMemoryByteEjj7Segment",
]);

/// The methods of a Carbon model with the reduced core, which is a base class
/// of the model. Its methods have thunks that take the core.
const CARBON_REDUCED: Methods = Methods::Core([
    "_ZN12Model_carbon5resetE9ResetType",
    "_ZN12Model_carbon7getCoreEj",
    "_ZThn8_N12Model_carbon4stepEm",
    "_ZThn8_N12Model_carbon7peekRegEiPm",
    "_ZThn8_N12Model_carbon7pokeRegEim",
    "_ZThn8_N12Model_carbon10readMemoryEmmPh7Segment",
    "_ZThn8_N12Model_carbon11writeMemoryEmmPKh7Segment",
]);

/// The methods of a Verilator model that has a core apart from it.
const DEVICE: Methods = Methods::Core([
    "_ZN12Model_device5resetE9ResetType",
    "_ZN12Model_device7getCoreEj",
    "_ZN10Model_core4stepEm",
    "_ZN4Avr87peekRegEiPm",
    "_ZN4Avr87pokeRegEim",
    "_ZN4Avr810readMemoryEmmPh7Segment",
    "_ZN4Avr811writeMemoryEmmPKh7Segment",
]);

const ATMEGA256: &str = "ATmega_DFP/simulator/linux64/libatmega256.so";

/// The cores. Those of the ATmega168P, the ATtiny102 and 104 and the tinyAVR
/// 0-, 1- and 2-series are Verilator models and the others are Carbon models,
/// with the same methods as the ATmega168P's on a class of their own.
///
/// A Carbon model needs `libcarbon5.so`, which has no SONAME, from beside
/// it. As shipped, its RPATH names a directory on Microchip's build machine.
/// The copy of the ATmega2560's in `resources` has it patched to `$ORIGIN`. The
/// ATtiny's have not: they take the `libcarbon5.so` that the ATmega2560's has
/// loaded, which is the same file.
const CORES: [Core; 14] = [
    Core {
        library: "ATmega_DFP/simulator/linux64/libatmega168p.so",
        after: None,
        devices: &["ATmega168P"],
        methods: Methods::Chip([
            "_ZN15Model_verilator5resetE9ResetType",
            "_ZN15Model_verilator4stepEm",
            "_ZN15Model_verilator5getPCEv",
            "_ZN15Model_verilator15getCycleCounterEv",
            "_ZN15Model_verilator14peekMemoryByteEj7Segment",
            "_ZN15Model_verilator14pokeMemoryByteEjj7Segment",
        ]),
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
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattiny10.so",
        after: Some(ATMEGA256),
        devices: &["ATtiny4", "ATtiny5", "ATtiny9", "ATtiny10"],
        methods: CARBON_REDUCED,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattiny20.so",
        after: Some(ATMEGA256),
        devices: &["ATtiny20"],
        methods: CARBON_REDUCED,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattiny40.so",
        after: Some(ATMEGA256),
        devices: &["ATtiny40"],
        methods: CARBON_REDUCED,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattinyp.so",
        after: None,
        devices: &["ATtiny102", "ATtiny104"],
        methods: DEVICE,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattinyxf.so",
        after: None,
        devices: &["ATtiny804", "ATtiny806", "ATtiny807", "ATtiny1604", "ATtiny1606", "ATtiny1607"],
        methods: DEVICE,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattinyxb.so",
        after: None,
        devices: &[
            "ATtiny202",
            "ATtiny204",
            "ATtiny402",
            "ATtiny404",
            "ATtiny406",
            "ATtiny212",
            "ATtiny214",
            "ATtiny412",
            "ATtiny414",
            "ATtiny416",
        ],
        methods: DEVICE,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattinyxa.so",
        after: None,
        devices: &["ATtiny417", "ATtiny814", "ATtiny816", "ATtiny817"],
        methods: DEVICE,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattinyxc.so",
        after: None,
        devices: &["ATtiny1614", "ATtiny1616", "ATtiny1617"],
        methods: DEVICE,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattinyxd.so",
        after: None,
        devices: &["ATtiny3216", "ATtiny3217"],
        methods: DEVICE,
    },
    Core {
        library: "ATtiny_DFP/simulator/linux64/libattinyxh.so",
        after: None,
        devices: &["ATtiny1624", "ATtiny1626", "ATtiny1627"],
        methods: DEVICE,
    },
];

/// A `Model_verilator*`, `Model_carbon*`, `Model_device*` or `Avr8*`, the
/// object the core's C++ methods take as their first argument.
type This = *mut c_void;

/// The core's functions. The C++ methods are called by their mangled
/// names, which is how a C++ compiler calls them on this platform.
struct Functions {
    /// `model_ctor(device, error)`: a model, or null with `error` filled
    /// in. The Carbon core takes the device alone, and ignores `error`.
    ctor: unsafe extern "C" fn(*const c_char, *mut u8) -> This,
    dtor: unsafe extern "C" fn(This),
    reset: unsafe extern "C" fn(This, c_int) -> c_int,
    calls: Calls,
}

/// The functions of a model that differ by what it has: [`Methods`].
enum Calls {
    Chip(ChipCalls),
    Core(CoreCalls),
}

/// The methods of a model that is the chip.
struct ChipCalls {
    step: unsafe extern "C" fn(This, u64) -> c_int,
    /// The PC in bytes.
    pc: unsafe extern "C" fn(This) -> u32,
    cycles: unsafe extern "C" fn(This) -> u64,
    peek: unsafe extern "C" fn(This, u32, c_int) -> u32,
    poke: unsafe extern "C" fn(This, u32, u32, c_int),
}

/// The methods of a model with a core apart from it. All but the first take
/// the core.
struct CoreCalls {
    core: unsafe extern "C" fn(This, c_uint) -> This,
    step: unsafe extern "C" fn(This, u64) -> This,
    /// Read the register of a number, [`register`], and return whether there is
    /// one.
    register_peek: unsafe extern "C" fn(This, c_int, *mut u64) -> c_int,
    register_poke: unsafe extern "C" fn(This, c_int, u64) -> c_int,
    /// Read bytes from an address of a memory.
    read: unsafe extern "C" fn(This, u64, u64, *mut u8, c_int) -> c_int,
    write: unsafe extern "C" fn(This, u64, u64, *const u8, c_int) -> c_int,
}

/// The numbers that `Avr8::peekReg` has for the core's registers, after r0 to
/// r31.
mod register {
    use std::ffi::c_int;

    /// In bytes.
    pub const PC: c_int = 0x100;
    pub const SP: c_int = 0x102;
    pub const SREG: c_int = 0x103;
    pub const CYCLES: c_int = 0x104;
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
            reset: function(symbol(match core.methods {
                Methods::Chip(names) => names[0],
                Methods::Core(names) => names[0],
            })?),
            calls: match core.methods {
                Methods::Chip([_, step, pc, cycles, peek, poke]) => Calls::Chip(ChipCalls {
                    step: function(symbol(step)?),
                    pc: function(symbol(pc)?),
                    cycles: function(symbol(cycles)?),
                    peek: function(symbol(peek)?),
                    poke: function(symbol(poke)?),
                }),
                Methods::Core([_, core, step, register_peek, register_poke, read, write]) => {
                    Calls::Core(CoreCalls {
                        core: function(symbol(core)?),
                        step: function(symbol(step)?),
                        register_peek: function(symbol(register_peek)?),
                        register_poke: function(symbol(register_poke)?),
                        read: function(symbol(read)?),
                        write: function(symbol(write)?),
                    })
                }
            },
        })
    }
}

/// A memory of the chip, as the core numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Space {
    /// Program memory, by byte address.
    Flash = 0,
    /// The data space: the CPU registers, but on the ATtiny10, 20, 40, 104
    /// and 1614, the I/O registers and SRAM.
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
    /// Its core, if that is apart from it.
    core: This,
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

    /// A model of an ATtiny10, held in reset until [`Model::reset`].
    pub fn attiny10() -> Result<Model, Error> {
        Model::new("ATtiny10")
    }

    /// A model of an ATtiny20, held in reset until [`Model::reset`].
    pub fn attiny20() -> Result<Model, Error> {
        Model::new("ATtiny20")
    }

    /// A model of an ATtiny40, held in reset until [`Model::reset`].
    pub fn attiny40() -> Result<Model, Error> {
        Model::new("ATtiny40")
    }

    /// A model of an ATtiny102, held in reset until [`Model::reset`].
    pub fn attiny102() -> Result<Model, Error> {
        Model::new("ATtiny102")
    }

    /// A model of an ATtiny104, held in reset until [`Model::reset`].
    pub fn attiny104() -> Result<Model, Error> {
        Model::new("ATtiny104")
    }

    /// A model of an ATtiny1614, held in reset until [`Model::reset`].
    pub fn attiny1614() -> Result<Model, Error> {
        Model::new("ATtiny1614")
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
        let core = match &functions.calls {
            Calls::Chip(_) => this,
            // SAFETY: this is a live model, and a chip has a core 0.
            Calls::Core(calls) => unsafe { (calls.core)(this, 0) },
        };
        assert!(!core.is_null(), "a chip has a core");
        Ok(Model { this, core, functions, _only_one: only_one })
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
        // SAFETY: this and core are of a live model.
        unsafe {
            match &self.functions.calls {
                Calls::Chip(calls) => {
                    (calls.step)(self.this, 1);
                }
                Calls::Core(calls) => {
                    (calls.step)(self.core, 1);
                }
            }
        }
    }

    /// The program counter, as a word address.
    pub fn pc(&self) -> u32 {
        match &self.functions.calls {
            // SAFETY: this is a live model.
            Calls::Chip(calls) => unsafe { (calls.pc)(self.this) / 2 },
            Calls::Core(calls) => self.register(calls, register::PC) as u32 / 2,
        }
    }

    /// The cycle counter. It reads 1 after a reset.
    pub fn cycles(&self) -> u64 {
        match &self.functions.calls {
            // SAFETY: this is a live model.
            Calls::Chip(calls) => unsafe { (calls.cycles)(self.this) },
            Calls::Core(calls) => self.register(calls, register::CYCLES),
        }
    }

    /// The register of the core that `number` names.
    fn register(&self, calls: &CoreCalls, number: c_int) -> u64 {
        let mut value = 0;
        // SAFETY: core is of a live model, and value takes the register.
        let found = unsafe { (calls.register_peek)(self.core, number, &raw mut value) };
        assert!(found > 0, "the core has no register {number:#x}");
        value
    }

    /// Read a byte as the debugger does.
    pub fn peek(&self, space: Space, addr: u32) -> u8 {
        match &self.functions.calls {
            // SAFETY: this is a live model. An address outside the space
            // reads as 0.
            Calls::Chip(calls) => unsafe { (calls.peek)(self.this, addr, space as c_int) as u8 },
            Calls::Core(calls) => {
                let mut byte = 0;
                // SAFETY: core is of a live model, and byte takes the one byte
                // asked for.
                unsafe {
                    (calls.read)(self.core, addr.into(), 1, &raw mut byte, space as c_int);
                }
                byte
            }
        }
    }

    /// Write a byte as the debugger does.
    pub fn poke(&mut self, space: Space, addr: u32, value: u8) {
        match &self.functions.calls {
            // SAFETY: this is a live model. A write outside the space is
            // ignored.
            Calls::Chip(calls) => unsafe {
                (calls.poke)(self.this, addr, u32::from(value), space as c_int);
            },
            // SAFETY: core is of a live model, and value is the one byte given.
            Calls::Core(calls) => unsafe {
                (calls.write)(self.core, addr.into(), 1, &raw const value, space as c_int);
            },
        }
    }

    /// Write bytes into flash from a byte address.
    pub fn flash_load(&mut self, addr: u32, bytes: &[u8]) {
        for (byte_addr, &byte) in (addr..).zip(bytes) {
            self.poke(Space::Flash, byte_addr, byte);
        }
    }

    pub fn sp(&self) -> u16 {
        match &self.functions.calls {
            Calls::Chip(_) => {
                u16::from_le_bytes([self.peek(Space::Data, 0x5D), self.peek(Space::Data, 0x5E)])
            }
            Calls::Core(calls) => self.register(calls, register::SP) as u16,
        }
    }

    pub fn sreg(&self) -> u8 {
        match &self.functions.calls {
            Calls::Chip(_) => self.peek(Space::Data, 0x5F),
            Calls::Core(calls) => self.register(calls, register::SREG) as u8,
        }
    }

    /// The CPU registers r0 to r31. The reduced core, which has r16 to r31
    /// alone, gives those as r0 to r15 too.
    pub fn registers(&self) -> [u8; 32] {
        std::array::from_fn(|r| match &self.functions.calls {
            Calls::Chip(_) => self.peek(Space::Data, r as u32),
            Calls::Core(calls) => self.register(calls, r as c_int) as u8,
        })
    }

    /// Set the CPU register r`number`. The reduced core has the value only
    /// until its next step.
    pub fn register_poke(&mut self, number: u8, value: u8) {
        match &self.functions.calls {
            Calls::Chip(_) => self.poke(Space::Data, number.into(), value),
            // SAFETY: core is of a live model.
            Calls::Core(calls) => unsafe {
                (calls.register_poke)(self.core, number.into(), value.into());
            },
        }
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
