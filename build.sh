#!/usr/bin/env sh
# Run from the repository root. Builds the WASM package into web/pkg.
# Usage: ./build.sh          build only
#        ./build.sh serve    build, then serve web/ on http://localhost:8080
set -e
wasm-pack build --release --target web --out-dir web/pkg --no-typescript
if [ "$1" = "serve" ]; then
  echo "Serving on http://localhost:8080"
  python3 -m http.server 8080 --directory web
fi
