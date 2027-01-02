{
  description = "Microsim: run unmodified microcontroller firmware on simulated hardware";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    # The toolchain of rust-toolchain.toml, for the development shell.
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      rust-overlay,
    }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
        "x86_64-darwin"
        "aarch64-darwin"
      ];
      forAllSystems =
        f:
        nixpkgs.lib.genAttrs systems (
          system:
          f (
            import nixpkgs {
              inherit system;
              overlays = [ rust-overlay.overlays.default ];
            }
          )
        );
    in
    {
      packages = forAllSystems (
        pkgs:
        let
          inherit (pkgs) lib;
          cargo = lib.importTOML ./Cargo.toml;
        in
        {
          # The `microsim` command.
          microsim = pkgs.rustPlatform.buildRustPackage {
            pname = "microsim";
            inherit (cargo.workspace.package) version;
            # Only the workspace and the files its tests share, so that
            # changes to anything else do not rebuild it.
            src = lib.fileset.toSource {
              root = ./.;
              fileset = lib.fileset.unions (
                [
                  ./Cargo.toml
                  ./Cargo.lock
                  ./LICENSE-APACHE
                  ./LICENSE-MIT
                  ./firmware
                ]
                ++ map (member: ./. + "/${member}") cargo.workspace.members
              );
            };
            cargoLock.lockFile = ./Cargo.lock;
            cargoBuildFlags = [
              "--package"
              "microsim-cli"
            ];
            # The CLI's own tests. The others need the resources submodule.
            cargoTestFlags = [
              "--package"
              "microsim-cli"
            ];
            meta = {
              description = "Run firmware on a simulated microcontroller";
              license = with lib.licenses; [
                mit
                asl20
              ];
              mainProgram = "microsim";
            };
          };
          default = self.packages.${pkgs.stdenv.hostPlatform.system}.microsim;

          # The reference tracers of the differential tests, which are
          # #[ignore]d:
          # `cargo test --workspace --no-fail-fast -- --include-ignored`.
          simavr-trace = pkgs.stdenv.mkDerivation {
            name = "simavr-trace";
            src = ./tools/simavr-trace;
            buildInputs = [
              pkgs.simavr
              pkgs.libelf
            ];
            buildPhase = ''
              $CC -O2 -Wall -Wextra -I${pkgs.simavr}/include/simavr \
                -o simavr-trace trace.c -lsimavr -lelf -lm
            '';
            installPhase = "install -Dm755 simavr-trace $out/bin/simavr-trace";
          };
          unicorn-trace = pkgs.stdenv.mkDerivation {
            name = "unicorn-trace";
            src = ./tools/unicorn-trace;
            buildInputs = [ pkgs.unicorn ];
            buildPhase = ''
              $CC -O2 -Wall -Wextra -o unicorn-trace trace.c -lunicorn -lm -lpthread
            '';
            installPhase = "install -Dm755 unicorn-trace $out/bin/unicorn-trace";
          };
          # ucsim_stm8 from SDCC, driven by a script.
          ucsim-trace = pkgs.writeShellApplication {
            name = "ucsim-trace";
            runtimeInputs = [
              pkgs.sdcc
              pkgs.gawk
            ];
            text = builtins.readFile ./tools/ucsim-trace/ucsim-trace;
          };
          # GDB's MSP430 simulator, the one msp430-elf-run runs, driven by
          # GDB's Python. nixpkgs builds GDB without its simulator, and
          # names the target's compiler in its safe paths, which this leaves
          # out: msp430-elf GCC 16 does not build (it fails on libstdc++).
          msp430-gdb = pkgs.pkgsCross.msp430.buildPackages.gdb.override {
            enableSim = true;
            safePaths = [
              "$debugdir"
              "$datadir/auto-load"
            ];
          };
          msp430-trace = pkgs.runCommand "msp430-trace" { nativeBuildInputs = [ pkgs.makeWrapper ]; } ''
            install -Dm644 ${./tools/msp430-trace/trace.py} $out/bin/trace.py
            install -Dm755 ${./tools/msp430-trace/msp430-trace} $out/bin/msp430-trace
            wrapProgram $out/bin/msp430-trace \
              --set MSP430_GDB ${self.packages.${pkgs.stdenv.hostPlatform.system}.msp430-gdb}/bin/msp430-elf-gdb
          '';
          # Hazard3's RTL at the revision in the RP2350, simulated with
          # Verilator.
          hazard3-trace = pkgs.stdenv.mkDerivation {
            name = "hazard3-trace";
            src = ./tools/hazard3-trace;
            nativeBuildInputs = [ pkgs.verilator ];
            makeFlags = [
              "HAZARD3=${
                pkgs.fetchFromGitHub {
                  owner = "Wren6991";
                  repo = "Hazard3";
                  rev = "86fc4e3f2dbe457ba289921b9985c76bf16d9b8f";
                  hash = "sha256-DbLZoBvKING5rUHSdxh9vC7ZWVtiioUyNzKhrZeWRR0=";
                }
              }"
            ];
            installPhase = "install -Dm755 hazard3-trace $out/bin/hazard3-trace";
          };
        }
      );

      devShells = forAllSystems (
        pkgs:
        let
          tools = self.packages.${pkgs.stdenv.hostPlatform.system};
          # rustfmt from a pinned nightly, for the comment wrapping that
          # rustfmt.toml asks for. CI installs the same nightly, in
          # .github/workflows/ci.yml: change the two together.
          rustfmt = pkgs.rust-bin.nightly."2026-12-08".rustfmt;
          # TI's msp430-gcc support files, the witness of the MSP430
          # descriptions, in one directory as the include directory of TI's
          # archive has them. nixpkgs splits them into include and lib. CI
          # downloads the same version, in .github/workflows/ci.yml.
          msp430-support-files = pkgs.runCommand "msp430-support-files" { } ''
            mkdir $out
            ln -s ${pkgs.pkgsCross.msp430.msp430GccSupport}/include/* $out/
            ln -s ${pkgs.pkgsCross.msp430.msp430GccSupport}/lib/* $out/
          '';
          # Raspberry Pi's GCC for the Hazard3, riscv32-pico-elf-gcc, whose
          # newlib has the ABI that the Pico SDK builds with. That of nixpkgs
          # has the one with doubles in registers.
          rpi-riscv-toolchain =
            let
              release = "https://github.com/raspberrypi/pico-sdk-tools/releases/download/v2.3.1-0";
              mac = {
                name = "mac.zip";
                hash = "sha256-GGU4QUhX4xASqqQfX37P3uW71C/j9OwEcjKsBtNaJME=";
              };
              archive =
                {
                  x86_64-linux = {
                    name = "x86_64-lin.tar.gz";
                    hash = "sha256-/Dbxs3+Z3lSjWBFUQ2OAI9404V/hmecY5QzKTSEufp8=";
                  };
                  aarch64-linux = {
                    name = "aarch64-lin.tar.gz";
                    hash = "sha256-t6LANlrEX62dvzhLI2c4wABFFwtZ/PpzUBhbrDPfAok=";
                  };
                  x86_64-darwin = mac;
                  aarch64-darwin = mac;
                }
                .${pkgs.stdenv.hostPlatform.system};
            in
            pkgs.stdenv.mkDerivation {
              pname = "rpi-riscv-toolchain";
              version = "16";
              src = pkgs.fetchurl {
                url = "${release}/riscv-toolchain-16-${archive.name}";
                inherit (archive) hash;
              };
              # The archives have no directory around their files.
              sourceRoot = "toolchain";
              unpackCmd = "mkdir toolchain && bsdtar -xf $curSrc -C toolchain";
              nativeBuildInputs = [
                pkgs.libarchive
              ]
              ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.autoPatchelfHook ];
              buildInputs = pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [
                pkgs.stdenv.cc.cc.lib
                pkgs.zstd
              ];
              dontConfigure = true;
              dontBuild = true;
              # It would strip the libraries for the chip too.
              dontStrip = true;
              # Without GDB, which needs more libraries.
              installPhase = "rm bin/*-gdb* && cp -r . $out";
            };
          # The Sail reference model of RISC-V, sail_riscv_sim, in the version
          # that riscv/tests/arch/build.sh asks for. nixpkgs has an older one.
          sail-riscv =
            let
              version = "0.17.1";
              archive =
                {
                  x86_64-linux = {
                    name = "Linux-x86_64";
                    hash = "sha256-hAzG5Rg0rZ7ykGu5b5SK7m1eGN2+bUD8MDEMWLnYiT0=";
                  };
                  aarch64-linux = {
                    name = "Linux-aarch64";
                    hash = "sha256-ajIqYnu8svs3hURSHu3pD4plK8AYxBUod0GWYYydOdg=";
                  };
                  aarch64-darwin = {
                    name = "Mac-arm64";
                    hash = "sha256-1MtiADysTktncepgR33I1oughE4K+ssSuhRmu52AHzs=";
                  };
                }
                .${pkgs.stdenv.hostPlatform.system}
                  or (throw "Sail has no binary for ${pkgs.stdenv.hostPlatform.system}");
            in
            pkgs.stdenv.mkDerivation {
              pname = "sail-riscv";
              inherit version;
              src = pkgs.fetchurl {
                url = "https://github.com/riscv/sail-riscv/releases/download/${version}/sail-riscv-${archive.name}.tar.gz";
                inherit (archive) hash;
              };
              nativeBuildInputs = pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [
                pkgs.autoPatchelfHook
              ];
              buildInputs = pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [
                pkgs.stdenv.cc.cc.lib
              ];
              dontConfigure = true;
              dontBuild = true;
              installPhase = "install -D bin/sail_riscv_sim $out/bin/sail_riscv_sim";
            };
        in
        {
          # What riscv/tests/arch/build.sh needs, on its own as only that needs
          # Sail.
          riscv-arch-test = pkgs.mkShell {
            packages = [
              sail-riscv
              pkgs.uv
              pkgs.python3
              pkgs.gnumake
              pkgs.pkgsCross.riscv32-embedded.buildPackages.gcc
            ];
            # Not a Python of the system, which uv may prefer.
            UV_PYTHON = "${pkgs.python3}/bin/python3";
            # Of the packages that uv builds, pyjson5 links to it.
            LD_LIBRARY_PATH = pkgs.lib.makeLibraryPath [ pkgs.stdenv.cc.cc.lib ];
          };

          # What rp/tests/firmware/build.sh needs, on its own as Raspberry Pi's
          # toolchain is a large download.
          rpi-firmware = pkgs.mkShell {
            packages = [
              # The programs in Rust have different toolchains, each with a
              # rust-toolchain.toml.
              pkgs.rustup
              pkgs.gcc-arm-embedded
              rpi-riscv-toolchain
              pkgs.cmake
              # For the sources of PicoRVD.
              pkgs.curl
              pkgs.gnumake
              pkgs.python3
            ];
          };

          default = pkgs.mkShell {
            packages = [
              (pkgs.rust-bin.fromRustupToolchainFile ./rust-toolchain.toml)
              pkgs.taplo
              pkgs.cargo-deny
              pkgs.cargo-hack
              pkgs.cargo-nextest
              pkgs.cargo-semver-checks
              # For scripts/semver.sh.
              pkgs.curl
              pkgs.jq
              # The book of docs/.
              pkgs.mdbook

              # Test firmware: avr-gcc with avr-libc, arm-none-eabi-gcc
              # with newlib, riscv32-none-elf-gcc with newlib, cc65 for the
              # W65C02S, SDCC for the STM8, the Pico SDK's pioasm, and
              # msp430-elf-gcc. Its GCC 16 does not build, so it is GCC 14.
              pkgs.pkgsCross.avr.buildPackages.gcc
              pkgs.gcc-arm-embedded
              pkgs.pkgsCross.riscv32-embedded.buildPackages.gcc
              pkgs.cc65
              pkgs.sdcc
              pkgs.pioasm
              pkgs.pkgsCross.msp430.buildPackages.gcc14
              # What the Pico SDK builds with, apart from GCC.
              pkgs.cmake
              pkgs.python3

              # The differential tests' reference tracers, and what it
              # takes to rebuild them with the Makefiles in tools/.
              tools.simavr-trace
              tools.unicorn-trace
              tools.hazard3-trace
              tools.ucsim-trace
              tools.msp430-trace
              pkgs.gnumake
              pkgs.verilator

              # Text from the datasheets: pdftotext.
              pkgs.poppler-utils
            ]
            # Counts the instructions of `just bench`.
            ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.valgrind ];
            SIMAVR_TRACE = "${tools.simavr-trace}/bin/simavr-trace";
            UNICORN_TRACE = "${tools.unicorn-trace}/bin/unicorn-trace";
            HAZARD3_TRACE = "${tools.hazard3-trace}/bin/hazard3-trace";
            UCSIM_TRACE = "${tools.ucsim-trace}/bin/ucsim-trace";
            MSP430_TRACE = "${tools.msp430-trace}/bin/msp430-trace";
            MSP430_SUPPORT_FILES = "${msp430-support-files}";
            # The linker of riscv32-none-elf-gcc takes neither `-z relro`
            # nor `-z now`, which nixpkgs' wrapper passes it by default.
            hardeningDisable = [
              "relro"
              "bindnow"
            ];
            # cargo fmt runs the rustfmt that RUSTFMT names.
            RUSTFMT = "${rustfmt}/bin/rustfmt";
            # Microchip's simulator, which tools/mchp loads, needs libstdc++. It
            # is for Linux only.
            LD_LIBRARY_PATH = pkgs.lib.optionalString pkgs.stdenv.hostPlatform.isLinux (
              pkgs.lib.makeLibraryPath [ pkgs.stdenv.cc.cc.lib ]
            );
          };
        }
      );

      formatter = forAllSystems (pkgs: pkgs.nixfmt);
    };
}
