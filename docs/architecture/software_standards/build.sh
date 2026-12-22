#!/usr/bin/env bash
# Rebuild the figures and the PDF: bash build.sh
# Needs graphviz (dot), the system python3 with matplotlib, and latexmk/pdflatex.
set -euo pipefail
cd "$(dirname "$0")"
dot -Tpdf figures/tf_frames.dot -o figures/tf_frames.pdf
dot -Tpdf figures/safety_layers.dot -o figures/safety_layers.pdf
/usr/bin/python3 figures/make_packet_fig.py figures/packet_layout.pdf
latexmk -pdf -interaction=nonstopmode -halt-on-error software_standards.tex
latexmk -c software_standards.tex
