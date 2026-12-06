# Writing rules for the report

These rules apply to the report in `Advanced_mechatronics_project/chapters/main.tex`.

## Voice
- No "we", "us" or "our". Use the past tense, mostly passive or impersonal:
  - "the network was recorded"
  - "the interface developed in this project"
- Even flow: no semicolons and no colons in running text or captions. Write two sentences, or join them with
  "and", "since", "because" or "which". A colon is only used after the bold label of a list item.
- A sentence that introduces a list ends with a full stop, not a colon: "The main limitations are listed below."
- Tables follow the same rule. Write "neither, slowed to 0.2 m/s", not "neither: slowed to 0.2 m/s".
- Avoid AI-sounding habits: no "X is what Y", no sentences starting with "And", no dramatic one-liners
  ("This was half a success.", "The price is that...").
- Headings and bold list labels are plain noun phrases ("Blocking motion calls", "Timeout on the link"), not
  slogans or contrasts ("A Python library, not a ROS 2 node", "Silence means stop", "Fix what is safe to fix, refuse the rest").
- One spelling throughout: British "behaviour", "colour", "metre", but "localization", as in the chapter title.

## Red thread
- No ambiguous text. Name the thing instead of "it" when two things could be meant, give the number instead of
  "a few", "a short moment" or "crept", and say what happens instead of "goes quiet" ("stops sending data for one
  second"). A sensor's lowest reading is not a distance ("under 0.3 m, the lowest sonar reading", not "0.28 m").
- Never mention something the reader has no context for yet.
- Use plain words over hard ones. Explain a term the first time it appears when a mechatronics reader may not
  know it, for example SSH, UDP, ROS 2, SDK, heartbeat, voxel and ICP. Don't explain common tools and formats in
  passing ("H.264, the common format for video", "rviz, the standard viewer for ROS 2 data").
- Every section with subsections starts with a short paragraph that says what it covers.
- Every figure, table and listing is referred to in the running text ("as shown in Figure~\ref{...}").
- Use section and chapter references sparingly. Keep them where the reader really needs to look elsewhere, such as
  the report outline, pointers to a specific result ("tested in Section~\ref{sec:res-glass}") and summary tables.
  Don't point back to something the reader has just read or can remember ("the depth camera of
  Subsection~\ref{...}"). Write "the depth camera".
- Opening paragraphs that list a chapter's or section's parts use plain words, not a \ref per part.

## Scope
- The scope is a quadruped robot with multiple sensors that navigates autonomously. Everything in the report serves
  that: bringing the robot up and commanding it, the sensors and their fusion, mapping, localization, navigation,
  and the safety of all of it.
- Leave out small details outside that scope, such as the robot's built-in tricks, gait and crawl commands, speech,
  start-up fixes for unrelated programs, and how the app's own switches work.
- Never write about what was not done. No "further work", no "left for later", no "partly reached". The course
  description was a ceiling, not a checklist, and the rest continues as a master's thesis. Limitations of what was
  built are fine and stay in each chapter's limitations section.
- No data privacy or GDPR. It is out of scope.
- The use case: the robot carried components (dummy circuit boards, in a box on its back) between two places that
  stand for a disassembly station and a sorting station. A person loaded and unloaded the box. The robot is only the
  carrier. No payload weight is given.

## Naming
- "The app": the vendor's control app. The handheld is named once as the device it runs on. After that, use
  "the app".
- "The interface", or the package `lite3`: the code written in this project. "SDK" means only the vendor's
  motion SDK.
- "The Orin": the added computer. "Jetson" appears only in product names.
- The bridge on campus is never named. Write "the long route to another building".

## Design, not a change log
The report describes the finished system, not the commits that led to it (user, 2026-12-06).
- Write the design as it is, with its reason. "The bridge passes on each report at most 50 times a second, since
  the perception computer cannot read more", not "the bridge was changed to pass on..." or "two changes fixed this".
- Avoid change words for the system itself, such as "was changed", "was replaced", "fixed", "now", "at first",
  "found by chance", "originally" and "the original setting was".
- No bug stories or anecdotes. Give the reason in general terms instead of the incident: "closer points are false
  matches", not "a false match on a railing once put a point 12 cm in front of the lens". The same goes for "on one
  walk the robot walked into a glass door" and "which sensor was which was found by holding a book in front of each".
- Don't give the old value next to the new one ("0.7 m rather than the original 1.5 m"). See also Numbers.
- Leave out implementation details that change nothing a reader sees or uses, such as how a value is clamped in
  Python, what a second press of Ctrl-C does, the order of shutting down, or how many times a stop is resent. The
  test is whether a reader of the report would miss it.
- A table of changed settings lists only settings that were changed.
- The exception is the Software chapter's "Gaining Control of the Robot", which tells how the way to command the robot
  was found, on purpose. Keep it a story, but without process asides ("the work went back and forth between several
  leads").

## Numbers
- Don't overdo results (user, 2026-12-06). Give the result that answers the question, not every statistic the log
  allows. Leave out secondary numbers such as percentiles, planned lengths, small tilt angles, a "measured" column
  beside the nominal one, and estimates that need a hedge ("by the localizer's own estimate").
- Don't state the obvious. If no reader would expect otherwise, leave it out ("the robot carried the added hardware
  on every walk", "the robot stood still while it was measured").
- Describe how a test was done, not how the project got there. Keep what a reader needs to repeat or trust a test:
  where it was, what was measured and with what ("distances measured with a tape measure", "both tracks start from
  the same pose"). Leave out the history of the work: how many runs it took, the order things were tried in, and
  tuning ("the settings were tuned over many recorded runs, each followed by one change").
- Measured numbers go in the Results chapter, not in the design chapters. A design chapter says what was built
  and why, and points to the result.
- Only the final settings and their results are given. Earlier settings and their numbers are left out. The one
  exception is MPPI against RPP.
- Numbers read off a log are marked as approximate where the log only allows that.

## Code listings
- Keep them short and simplified. Placeholder names are fine.
- The logic must match the real code. Never paste code from the repository.

## Figures
- Figures and tables are placed with `[H]`, as in Overleaf.
- Diagrams are EPS files in `Figures/`, drawn from standalone TikZ sources.
- Never write TikZ inline in the report.

## Style model
- `Bachelor_Vaffel_gutta.pdf` in the repository root.

## Multi-floor mapping
- Multi-floor mapping was not tested properly, so the Results chapter (and the Discussion, which builds on it) gives
  no multi-floor results, such as the 972 m loop over four floors or how storeys were split. The design chapter still
  describes how storeys are split (user, 2026-12-06).
- The Discussion says once that multi-floor maps were not tested properly, mainly because the robot cannot yet walk
  stairs on its own. This is the one allowed "not done" statement (user, 2026-12-06).
