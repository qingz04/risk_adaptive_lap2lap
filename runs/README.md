# Archived experiment run records

This folder contains 15 paper-relevant run records in sequential display order, named `RUN-001` through `RUN-015`. The original E IDs remain the canonical scientific experiment IDs and are recorded in each archived run manifest and in [`../RUN_RENUMBERING.csv`](../RUN_RENUMBERING.csv). Use [`../EXPERIMENT_INDEX.csv`](../EXPERIMENT_INDEX.csv) to find a run by E ID.

The sequential folders preserve the run-local compact analysis, setup manifests, resolved ROS parameters, `v_mem` snapshots, monitor/intervention records, and logs. Raw MCAP bags and high-rate `analysis/timeseries/` exports remain in the sibling external raw-data package under their original E-named folders. The crosswalk records those paths.

The broader source archive had duplicate folders for planned endpoints and invalid startup attempts. Nine such folders from the earlier package draft are not copied here; the original project remains untouched. E064, E069, and E071 safety stops remain visible in the records and analysis denominators where applicable. Use `research_report/paper_ready/csv/` for the exact scored cohorts.
Per-run executable `.sh` and `.py` helper copies are archived under [`../tools/run_setup_archive/`](../tools/run_setup_archive/), with source path and SHA-256 in its `ARCHIVE_INDEX.csv`. Their recorded commands, hashes (where present), parameters, protocol, logs, analysis outputs, and raw-data crosswalk remain in the run records.
