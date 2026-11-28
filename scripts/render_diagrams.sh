#!/bin/bash
# Render every Graphviz source in docs/diagrams/ to PNG (needs graphviz: apt install graphviz).
cd "$(dirname "$0")/../docs/diagrams" || exit 1
for f in *.dot; do
    dot -Tpng -Gdpi=150 "$f" -o "${f%.dot}.png" && echo "rendered ${f%.dot}.png"
done
