.PHONY: test demo plots sweep

test:
	cd build && pytest -v

demo:
	python build/scripts/demo.py

plots:
	python build/scripts/generate_tier1_plots.py
	python build/scripts/generate_tier2_plots.py
	python build/scripts/generate_tier3_plots.py

sweep:
	python build/scripts/sweep.py
