# PIVOT revision experiments

Start at [the comparison register](comparisons/README.md). Read the current manuscript, the relevant baseline paper and the live revision plan and reviewer concerns before changing an experiment. Record the specific claim, paper sections and review IDs in the baseline folder. If access or protocol is uncertain, document the gap and ask before changing the experiment.

Update the baseline README and comparison register alongside each implementation, run or sanity check. Identify both source revisions, dirty patches, command, resolved configuration, raw run path and evidence. Use the existing FIF and PIVOT repositories in ~/fov_ws. The three FIF variants share one history. Keep their commit pins in the register. ActLoc and PIVOT have their own branches. The matched PC-Trace and PC-LogDet baselines share pc-trace-det.

The full FIF benchmark is joint xyz/yaw, joint with pitch and decoupled yaw/pitch, each with GP-T, GP-D, Quad-T, Quad-D, PC-T and PC-D. Use all nine routes (Mid, Top, Diagonal, Bottom, Left, Right, Side, Small U and Big U) on R1 and R2. The target is 324 FIF batches per localizer plus 18 shared PIVOT batches. GP-D and R1 Mid in the archives identify pilots only. Keep native FIF PC-T/D distinct from the separate matched PC search. Use the [selector grid](comparisons/README.md#full-fif-scope). Describe any requested subset explicitly and track missing cells. Count scheduled, attempted, completed and accepted cells separately.

The current task is harness and context preparation only. Use configuration checks and dry runs. Wait for the user's explicit request before starting any experiment, including a one-route pilot, field probe or scientific sanity check. Review changes one at a time.

Use the [live baseline review](https://app.notion.com/p/4379e1c6aea3813ba77dd7781dc1dbff) for working status and open decisions. Keep the [revision plan and raw reviews](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a) as the source for reviewer requirements. Review one modification at a time with the user. Log accepted formulations, sanity checks and results only when the user explicitly requests it.

Use the shared chrome-devtools MCP for browser work, inspect before interacting and use separate tabs with explicit page IDs. The fallback on this host is /home/vboxuser/.local/bin/codex-browser. Check Overleaf editor access before edits.

Maintain the comparison and pipeline tables in both the local register and the live Notion review. Update the corresponding baseline page in place. Include input producers, maps, routes, shared and changed stages, outputs, metric values with denominators, measured stage times, fairness, and open reporting decisions. When an archive changes, update its route tables and linked measurements in both locations. Keep scientific sign-off subject to the author’s review.
