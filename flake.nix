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
        in
        {
          default = pkgs.mkShell {
            packages = [
              (pkgs.rust-bin.fromRustupToolchainFile ./rust-toolchain.toml)
              pkgs.taplo
              pkgs.cargo-deny

              # Test firmware: avr-gcc with avr-libc, arm-none-eabi-gcc
              # with newlib, riscv32-none-elf-gcc with newlib, cc65 for the
              # W65C02S, SDCC for the STM8, and the Pico SDK's pioasm.
              pkgs.pkgsCross.avr.buildPackages.gcc
              pkgs.gcc-arm-embedded
              pkgs.pkgsCross.riscv32-embedded.buildPackages.gcc
              pkgs.cc65
              pkgs.sdcc
              pkgs.pioasm

              # The differential tests' reference tracers, and what it
              # takes to rebuild them with the Makefiles in tools/.
              tools.simavr-trace
              tools.unicorn-trace
              tools.hazard3-trace
              tools.ucsim-trace
              pkgs.gnumake
              pkgs.verilator

              # Text from the datasheets: pdftotext.
              pkgs.poppler-utils
            ];
            SIMAVR_TRACE = "${tools.simavr-trace}/bin/simavr-trace";
            UNICORN_TRACE = "${tools.unicorn-trace}/bin/unicorn-trace";
            HAZARD3_TRACE = "${tools.hazard3-trace}/bin/hazard3-trace";
            UCSIM_TRACE = "${tools.ucsim-trace}/bin/ucsim-trace";
            # cargo fmt runs the rustfmt that RUSTFMT names.
            RUSTFMT = "${rustfmt}/bin/rustfmt";
          };
        }
      );

      formatter = forAllSystems (pkgs: pkgs.nixfmt);
    };
}
