# PIVOT revision experiments

Start at [the comparison register](comparisons/README.md). Read the current manuscript, the relevant baseline paper and the live revision plan and reviewer concerns before changing an experiment. Record the specific claim, paper sections and review IDs in the baseline folder. If access or protocol is uncertain, document the gap and ask before changing the experiment.

Update the baseline README and comparison register alongside each implementation, run or sanity check. Identify both source revisions, dirty patches, command, resolved configuration, raw run path and evidence. Use the existing FIF and PIVOT repositories in ~/fov_ws. The three FIF variants share one history. Keep their commit pins in the register. ActLoc and PIVOT have their own branches. Both PC objectives share pc-trace-det.

Use the [live baseline review](https://app.notion.com/p/4379e1c6aea3813ba77dd7781dc1dbff) for working status and open decisions. Keep the [revision plan and raw reviews](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a) as the source for reviewer requirements. Review one modification at a time with the user. Log accepted formulations, sanity checks and results only when the user explicitly requests it.

Use the shared chrome-devtools MCP for browser work, inspect before interacting and use separate tabs with explicit page IDs. The fallback on this host is /home/vboxuser/.local/bin/codex-browser. Check Overleaf editor access before edits.
