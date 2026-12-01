{
  description = "State observers for mc_rtc";

  inputs.mc-rtc-nix.url = "github:mc-rtc/nixpkgs";

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkFlakoboros inputs (
      { lib, ... }:
      {
        overrideAttrs.mc-state-observation =
          { drv-prev, pkgs-final, ... }:
          {
            src = lib.cleanSource ./.;
            buildInputs = (drv-prev.buildInputs or [ ]) ++ [
              pkgs-final.jrl-cmakemodules
            ];
            nativeBuildInputs = (drv-prev.nativeBuildInputs or [ ]) ++ [
              pkgs-final.ninja
            ];
            cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [
              "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
              "-GNinja"
            ];
          };
      }
    );
}
