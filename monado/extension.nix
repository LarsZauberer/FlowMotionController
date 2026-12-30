{ pkgs, monado }:
let
  rustLibrary = import ../rust-library.nix { inherit pkgs; };
in
monado.overrideAttrs (old: {
  patches = (old.patches or [ ]) ++ [ ./integration.patch ];
  cmakeFlags = (old.cmakeFlags or [ ]) ++ [
    (pkgs.lib.cmakeBool "XRT_BUILD_DRIVER_FLOW_MOTION_CONTROLLER" true)
  ];
  postPatch = (old.postPatch or "") + ''

    mkdir -p src/xrt/drivers/flow_motion_controller flow_motion_controller_target/release
    cp ${./.}/flow_motion_controller{.c,.h,_bindings.h} src/xrt/drivers/flow_motion_controller/
    cp ${rustLibrary}/lib/libflow_motion_controller.a flow_motion_controller_target/release/
  '';
})
