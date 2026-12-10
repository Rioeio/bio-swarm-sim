.PHONY: test demo plots sweep

test:
	pytest -v

demo:
	python scripts/demo.py

plots:
	python scripts/generate_tier1_plots.py
	python scripts/generate_tier2_plots.py
	python scripts/generate_tier3_plots.py

sweep:
	python scripts/sweep.py
