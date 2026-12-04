#!/bin/sh
# build-deb.sh : the Dynomotion Cut Simulator (the Stock, simcut/) as a Debian package
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
#
#   packaging/build-deb.sh            -> ../dist/dynomotion-cut-simulator_<version>~<release>_<arch>.deb
#
# The package holds the engine built for the Python and the CPU of the system it is built on, so
# it is built once per Debian release and architecture (the name says which): on Debian 13 for
# Python 3.13, on Debian 12 for Python 3.11.  It installs under /usr/lib/dynomotion-cut-simulator
# and needs nothing of the rest of KMotionX at run time (README.md here is the user's guide and
# goes into the package).  The version is the one of packaging/changelog.
#
# Needs: g++, make, python3-dev, python3-pybind11 (pybind11-dev), dpkg-dev.  No root: the files
# are given to root in the archive (dpkg-deb --root-owner-group).  lintian runs when it is there.
#
#   OUT=<folder>         where the package goes (default: simcut/dist)
#   MAINTAINER="N <a>"   the package's Maintainer field
#   KMOTIONX_DIR=<dir>   the KMotionX tree with the engine and the tool images (default: this one)
set -eu

here=$(cd "$(dirname "$0")" && pwd)
simcut=$(dirname "$here")
KMOTIONX_DIR=${KMOTIONX_DIR:-$(cd "$simcut/../../.." && pwd)}
pkg=dynomotion-cut-simulator
maintainer=${MAINTAINER:-Dynomotion <support@dynomotion.com>}
out=${OUT:-$simcut/dist}

for tool in g++ make python3 python3-config dpkg-deb dpkg-shlibdeps dpkg-parsechangelog; do
    command -v "$tool" >/dev/null || { echo "build-deb.sh: $tool is missing" >&2; exit 1; }
done
python3 -m pybind11 --includes >/dev/null || { echo "build-deb.sh: python3-pybind11 is missing" >&2; exit 1; }

. /etc/os-release
case "${ID:-}" in
    debian|raspbian) release=deb${VERSION_ID:-} ;;
    *) release=${ID:-linux}${VERSION_ID:-} ;;
esac
version=$(dpkg-parsechangelog -l "$here/changelog" -S Version)~$release
arch=$(dpkg --print-architecture)
python_this=$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])')
python_next=$(python3 -c 'import sys; print("%d.%d" % (sys.version_info[0], sys.version_info[1] + 1))')

umask 022
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
root=$work/root
lib=$root/usr/lib/$pkg
doc=$root/usr/share/doc/$pkg

# the engine, built from clean in a folder of its own (the working tree's build is left alone)
mkdir "$work/src"
cp "$simcut/Makefile" "$simcut/simcut_module.cc" "$simcut/stdafx.h" "$work/src/"
make -C "$work/src" KMOTIONX_DIR="$KMOTIONX_DIR" >"$work/build.log" 2>&1 || { cat "$work/build.log" >&2; exit 1; }
module=$(ls "$work"/src/kmotion_simcut.*.so)

install -d "$lib/pictures" "$lib/ToolImages" "$doc/examples" "$root/DEBIAN"
install -m 644 "$simcut/stock_rc.py" "$simcut/kmotion_stock.py" "$simcut/gmoccapy_stock.py" "$simcut/axis_stock.py" "$lib/"
install -m 755 "$simcut/tool_dialog.py" "$simcut/tool_image.py" "$lib/"
install -m 644 "$module" "$lib/"
strip --strip-unneeded "$lib"/kmotion_simcut.*.so
install -m 644 "$simcut"/pictures/*.png "$lib/pictures/"
install -m 644 "$KMOTIONX_DIR"/KMotion/Data/ToolImages/*.wrl "$lib/ToolImages/"
install -m 644 "$here/README.md" "$doc/README.md"
install -m 644 "$here/copyright" "$doc/copyright"
install -m 644 "$simcut/stock-demo.ngc" "$simcut/3D_Chips with stock.ngc" "$doc/examples/"
gzip -9n <"$here/changelog" >"$doc/changelog.Debian.gz"
chmod 644 "$doc/changelog.Debian.gz"

# a smoke test of what was staged, with the Python it was built for: the module loads and cuts
# (check.py puts its own folder first on the path: a copy of it, away from the working tree's module)
cp "$simcut/check.py" "$work/check.py"
( cd "$work" && PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$lib" python3 "$work/check.py" >"$work/check.log" 2>&1 ) \
    || { cat "$work/check.log" >&2; echo "build-deb.sh: the built module fails its check" >&2; exit 1; }

# the libraries the engine needs, as the system's packages name them
mkdir "$work/debian"
printf 'Source: %s\n\nPackage: %s\nArchitecture: any\n' "$pkg" "$pkg" >"$work/debian/control"
shlibs=$(cd "$work" && dpkg-shlibdeps -O "$lib"/kmotion_simcut.*.so 2>/dev/null | sed -n 's/^shlibs:Depends=//p')
[ -n "$shlibs" ] || { echo "build-deb.sh: dpkg-shlibdeps found no dependencies" >&2; exit 1; }

sed -e "s/@VERSION@/$version/" -e "s/@ARCH@/$arch/" -e "s/@MAINTAINER@/$maintainer/" \
    -e "s/@SIZE@/$(du -sk --exclude=DEBIAN "$root" | cut -f1)/" \
    -e "s/@PYTHON@/python3 (>= $python_this~), python3 (<< $python_next)/" -e "s/@SHLIBS@/$shlibs/" \
    "$here/control.in" >"$root/DEBIAN/control"
install -m 755 "$here/postinst" "$here/prerm" "$root/DEBIAN/"
( cd "$root" && find usr -type f -print0 | LC_ALL=C sort -z | xargs -0 md5sum ) >"$root/DEBIAN/md5sums"
chmod 644 "$root/DEBIAN/md5sums" "$root/DEBIAN/control"

mkdir -p "$out"
deb=$out/${pkg}_${version}_${arch}.deb
dpkg-deb --root-owner-group --build "$root" "$deb" >/dev/null
echo "$deb"
dpkg-deb --info "$deb" | sed -n 's/^ \(Version\|Depends\|Installed-Size\):/  \1:/p'
if command -v lintian >/dev/null; then
    lintian "$deb" || true
fi
