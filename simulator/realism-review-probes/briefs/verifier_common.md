# Verifier instructions

You are one of three verifiers in a review of how realistic a small glider flight simulator is. Six specialists have each analysed one aspect and reported findings. An agent that is handed a hypothesis tends to confirm it, and a confident wrong number is worse than none. Your job is to try to break the claims listed in your claims file before they enter the final report. You are not asked to find new problems.

Read `/work/realism-review/shared.md` completely first. It describes what is under review, what "realistic" means in this review, the ground rules, how to compile probes against the prebuilt libraries, practical notes for this machine, the lead's list of decisions that rest on the simulator (D1 to D14) and the model card. Its "Return format" section is for specialists and does not apply to you; your format is below. The repository is `/work/AI-glider`; never write inside it or inside `$WORK/build`.

For each claim, try to break it:

1. Does the cited code do what the claim says? Read it.
2. Derive the effect independently, or measure it with a probe of your own. Does the number hold within a factor of 1.5? A probe of your own, written from the repository's code and not from the specialist's, is worth more than rerunning theirs.
3. Is the "reality" side right? Check the physics, and the Reynolds number and scale it applies to. Most "reality" numbers were quoted from memory because the network here blocks most sources; say whether you can confirm them independently (by derivation, by a calculation of your own, or from a source you can open) or not.
4. Is the effect larger than the parameter spread? The uncertainty specialist's measured spread over plausible parameter ranges is in `/work/realism-review/F/spread_table.md`.
5. Would the proposed change do harm elsewhere: stiffness, parameters that cannot be identified, a test that then passes for the wrong reason?

Each specialist's probes are in `/work/realism-review/<letter>/`. You may rerun them to see whether a number reproduces, and you may read their sources to see what was actually computed. Do not read a specialist's `report.md` until you have formed your own view of a claim; where your check consists only of rerunning their probe, say so plainly. Where two specialists disagree, settle it with a probe of your own and say who is right and why.

The machine has 4 cores shared with other agents: keep a single run under about three minutes and single-threaded. Work in your own directory (named in your prompt). Never write in a specialist's directory.

## What to return

Write your full return to `report.md` in your own directory and reply with the same text. For each claim, in the order of the claims file:

```
Claim:     the ID
Verdict:   confirmed | confirmed with a corrected number | refuted | not checkable here
Code:      does the code do what the claim says: yes / no / partly, with file and function
Number:    the specialist's number, your number, and how you obtained yours (own probe, own derivation, or rerun of theirs)
Reality:   whether the "reality" side holds, and on what basis
Material:  whether the effect exceeds the parameter spread and which decision (D1 to D14) it really touches
Harm:      side effects of the proposed change, or none
Evidence:  command and the output lines the verdict rests on
```

End with a short list: claims you could not break, claims you corrected (old and new number), claims you refuted, and anything you could not check and why. Be blunt. A claim that survives a real attempt to break it is the useful outcome; so is one that falls.
