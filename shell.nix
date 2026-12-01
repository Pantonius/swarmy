with import <nixpkgs> { };

mkShell {
  # nativeBuildInputs is usually what you want -- tools you need to run
  nativeBuildInputs = [ python312 python312Packages.virtualenv ];

  NIX_LD_LIBRARY_PATH = lib.makeLibraryPath [
    stdenv.cc.cc
    zlib
    libx11
    libxext
    libxcursor
    libxi
    libxfixes
    libxrandr
    libxscrnsaver
    wayland
    libxkbcommon
    libdecor
    libGL
  ];
  NIX_LD = lib.fileContents "${stdenv.cc}/nix-support/dynamic-linker";

  shellHook = ''
    export LD_LIBRARY_PATH=$NIX_LD_LIBRARY_PATH

    # (re)create the venv if it is missing, or if its interpreter was
    # garbage-collected out of the store by a nixpkgs bump
    if [ ! -x env/bin/python ]; then
      echo "Creating environment"
      rm -rf env
      virtualenv env
      env/bin/pip install -r requirements.txt
    fi

    echo "Sourcing virtualenv"
    source env/bin/activate
    python --version
  '';
}
