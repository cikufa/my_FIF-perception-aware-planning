# PIVOT revision experiments

Start at [the comparison register](comparisons/README.md). Read the current manuscript, the relevant baseline paper and the live revision plan and reviewer concerns before changing an experiment. Record the specific claim, paper sections and review IDs in the baseline folder. If access or protocol is uncertain, document the gap and ask before changing the experiment.

Update the baseline README and comparison register alongside each implementation, run or sanity check. Identify both source revisions, dirty patches, command, resolved configuration, raw run path and evidence. Use the existing FIF and PIVOT repositories in ~/fov_ws. The three FIF variants share one history. Keep their commit pins in the register. ActLoc and PIVOT have their own branches. The matched PC-Trace and PC-LogDet baselines share pc-trace-det.

The full FIF benchmark is joint xyz/yaw, joint with pitch and decoupled yaw/pitch, each with GP-T, GP-D, Quad-T, Quad-D, PC-T and PC-D. Use all nine routes (Mid, Top, Diagonal, Bottom, Left, Right, Side, Small U and Big U) on R1 and R2. The target is 324 FIF batches per localizer plus 18 shared PIVOT batches. GP-D and R1 Mid in the archives identify pilots only. Keep native FIF PC-T/D distinct from the separate matched PC search. Use the [selector grid](comparisons/README.md#full-fif-scope). Describe any requested subset explicitly and track missing cells. Count scheduled, attempted, completed and accepted cells separately.

The current task is harness and context preparation only. Use configuration checks and dry runs. Wait for the user's explicit request before starting any experiment, including a one-route pilot, field probe or scientific sanity check. Review changes one at a time.

Use the [live baseline review](https://app.notion.com/p/4379e1c6aea3813ba77dd7781dc1dbff) for working status and open decisions. Keep the [revision plan and raw reviews](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a) as the source for reviewer requirements. Review one modification at a time with the user. Log accepted formulations, sanity checks and results only when the user explicitly requests it.

Use the shared chrome-devtools MCP for browser work, inspect before interacting and use separate tabs with explicit page IDs. The fallback on this host is /home/vboxuser/.local/bin/codex-browser. Check Overleaf editor access before edits.

Maintain matching implementation tables in the main README and live Notion baseline review. Use short cells for inputs and producers, occlusion/FoV, optimizer and degrees of freedom, outputs, offline build, online stages and timer boundaries. Keep measurements, run evidence, sanity checks, fairness judgments and sign-off in the corresponding baseline subpages and local baseline records. Keep the requested matrix and metric definitions on the overview.


## Shared PIVOT context

For PIVOT/MyFoV work, before starting or resuming significant implementation in any thread, run `python3 ~/.local/share/pivot-supervisor/context/current/check_context.py`. Compare the release ID with the one last read in this thread. On a new, changed or unknown release, reopen current/START_HERE.md and L1.md, the relevant L2 decisions, your SESSIONS handoff, and the requirement and controls in REVISION_PLAN.md. All these files are under ~/.local/share/pivot-supervisor/context/current/. Recheck the release after reading and keep its ID in your working handoff. If the check fails or relevant source coverage is incomplete, consult Locus or the live plan before relying on affected guidance. Continue independent work and respect workspace and checkout rules for approvals and experiments.
