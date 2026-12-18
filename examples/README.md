# Examples

| Path | Content |
| --- | --- |
| `softwarex/` | The three illustrative examples of the SoftwareX article, the figure script and the summaries of the published runs. Start here. |
| `projects/` | A project file that opens in the interface (`File > Open`). |
| `*.py` in this folder | Scripts written during development: demonstrations (`synthetic_integration_demo.py`, `moving_base_demo.py`, `hydrodynamic_seakeeping_demo.py`, `leo_pass_experiment.py`, `handover_experiment.py`), numerical studies and acceptance checks of individual milestones. |

The development scripts write below `outputs/` in the repository root, which is not under version control. Several
of them drive the graphical interface and need the `gui` extra; some compare against records of earlier
development runs and stop when those records are absent. Parts of the test suite import these scripts, so they
are kept in place.
