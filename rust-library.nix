{ pkgs }:
pkgs.rustPlatform.buildRustPackage {
  pname = "flow-motion-controller-rust";
  version = "0.1.0";
  src = pkgs.lib.cleanSource ./.;
  cargoLock.lockFile = ./Cargo.lock;
  cargoBuildFlags = [
    "-p"
    "flow_motion_controller"
  ];
  doCheck = false;
  installPhase = ''
    mkdir -p $out/lib
    cp target/${pkgs.stdenv.hostPlatform.rust.rustcTarget}/release/libflow_motion_controller.a $out/lib/
  '';
}
