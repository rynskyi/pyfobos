{
  description = "Fast Python driver for RigExpert Fobos SDR and Fobos PRO receivers";

  inputs.nixpkgs.url = "github:nixos/nixpkgs/nixos-unstable";

  outputs =
    { self, nixpkgs }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
      ];
      forAllSystems = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
      version = (nixpkgs.lib.importTOML ./pyproject.toml).project.version;

      buildTools = pkgs: [
        pkgs.cmake
        pkgs.ninja
        pkgs.pkg-config
      ];
    in
    {
      # `nix develop`, then:
      #   python -m venv .venv
      #   .venv/bin/pip install --no-build-isolation --no-deps -e .
      #   .venv/bin/python -m pytest
      devShells = forAllSystems (pkgs: {
        default = pkgs.mkShell {
          packages = buildTools pkgs ++ [
            pkgs.libusb1
            pkgs.clang-tools # clang-format
            pkgs.python313
          ]
          # Listed one by one so that they land on PYTHONPATH, which the venv sees.
          ++ (with pkgs.python313.pkgs; [
            numpy
            pytest
            nanobind
            scikit-build-core
            pip
          ]);
        };
      });

      packages = forAllSystems (
        pkgs:
        let
          py = pkgs.python313.pkgs;
        in
        {
          default = py.buildPythonPackage {
            pname = "pyfobos";
            inherit version;
            src = self;
            pyproject = true;

            build-system = [
              py.scikit-build-core
              py.nanobind
            ];
            nativeBuildInputs = buildTools pkgs;
            dontUseCmakeConfigure = true; # scikit-build-core drives CMake
            buildInputs = [ pkgs.libusb1 ];
            dependencies = [ py.numpy ];

            pythonImportsCheck = [ "pyfobos" ];
            nativeCheckInputs = [ py.pytestCheckHook ];
          };
        }
      );
    };
}
