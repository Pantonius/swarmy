with import <nixpkgs> { };

let
  # LaTeX toolchain for assignment03/report/report.tex
  tex = texliveSmall.withPackages (ps: with ps; [
    latexmk

    # report.tex preamble
    comment
    svg # also needs inkscape at build time (see nativeBuildInputs)
    float
    wrapfig
    caption # provides subcaption
    amsmath
    amsfonts # amssymb
    tools # bm

    # student.sty
    tcolorbox
    environ
    mdframed
    etoolbox
    natbib

    # transitive dependencies
    pgf
    trimspaces
    pdfcol
    tikzfill
    listings
    listingsutf8
    needspace
    zref
    catchfile
    transparent
  ]);
in
mkShell {
  # nativeBuildInputs is usually what you want -- tools you need to run
  nativeBuildInputs = [
    python312
    python312Packages.virtualenv
    tex
    inkscape # required by the svg package to convert .svg figures
  ];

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
