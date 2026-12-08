{
  description = "ArduCopter on the Baochip-1x: pinned cross toolchain, QEMU and host tools";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-25.05";
  # Alternative soft-float library (hand-written RISC-V assembly), used only
  # for the optional comparison against libgcc.
  inputs.rvfplib = {
    url = "github:pulp-platform/RVfplib/9de634e25a7130f1d08a2434100aabd12581841b";
    flake = false;
  };

  outputs =
    {
      self,
      nixpkgs,
      rvfplib,
    }:
    let
      system = "aarch64-darwin";
      pkgs = import nixpkgs { inherit system; };
      # Bare-metal cross toolchain whose default target matches the Baochip-1x
      # core: libgcc and newlib are built for rv32imac/ilp32 (soft-float).
      cross = import nixpkgs {
        inherit system;
        crossSystem = {
          config = "riscv32-none-elf";
          libc = "newlib";
          gcc = {
            arch = "rv32imac_zicsr";
            abi = "ilp32";
          };
        };
      };
    in
    {
      # mkShell's stdenv provides the pinned host compiler (`clang`).
      devShells.${system}.default = pkgs.mkShell {
        # Keep the nix compiler wrappers from injecting hardening flags
        # (stack protector, relro, ...) that would change instruction counts.
        hardeningDisable = [ "all" ];
        packages = [
          cross.buildPackages.gcc
          cross.buildPackages.binutils
          pkgs.qemu
          pkgs.just
          pkgs.python3
          pkgs.uv
          pkgs.ruff
          pkgs.shellcheck
          pkgs.shfmt
        ];
        RVFPLIB_SRC = "${rvfplib}";
      };
    };
}
