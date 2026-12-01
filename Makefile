.PHONY: test demo plots

test:
	cd build && pytest -v

demo:
	python build/scripts/demo.py

plots:
	python build/scripts/generate_tier1_plots.py
	python build/scripts/generate_tier2_plots.py
