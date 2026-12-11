# Rule questions: Complete Tower, Sanctuary Mandate, Sky colour (checked 2026-12-10)

Sources: Rulebook V1.1 (31 pp.), Appendix V1.1, Redline V1.1, all from the organiser site. Page numbers are the printed page numbers of the Rulebook. No Rulebook revision newer than V1.1 and no published FAQ answer exists as of 2026-12-10. No community discussion of these rules was found (searches returned only earlier-year rulebooks), so everything below rests on the official text.

## 1. What the text says

| Topic | Quote / summary | Where |
|---|---|---|
| Complete Tower | "crowned with one Sky Block facing the correct team color" (two Earth Blocks plus one Sky Block, in order, on a Building Spot) | Rulebook V1.1, p.10, Sec. 2 (term list); 3.5.2, p.12 |
| Who completed it | "considered to have completed that tower (Complete Tower), even if the Earth Blocks beneath it were initially placed by the opposing team" (the team whose colour faces up) | 3.5.7, p.13 |
| Sanctuary Mandate | At least two Complete Towers standing at the same time, at least one in a Shared Area (L1 or L2). | 3.6.1, p.13; 4.5.1, p.16; term list p.10 |
| Mandate permanence | "permanently fulfilled even if the team's towers are later modified by the opponent" | 3.6.2, p.13 |
| Mustika conditions | TR may take a Mustika "only after it has fulfilled the Sanctuary Mandate"; 250 points are awarded "provided they have fulfilled the Sanctuary Mandate". | 3.6.7, p.13; 4.5.1, p.16; 8.5.3, p.23 |
| Sky colour scoring | Sky scores only if its top face is "fully one team color"; flipping on any tower is allowed ("stealing"). | 3.5.6, 3.5.8, pp.12-13; 8.3.2, p.23 |
| Sky orientation | Initial layout is a mirror-symmetric colour pattern on the 5x5 grid (Fig. 4, p.14). The Appendix only says the Sky Block is red on one side and blue on the other and gives no per-cell orientation. | Rulebook Fig. 4; Appendix V1.1 Sec. 2 |
| Opponent blocks in shared spots | "a tower may be composed of blocks from both teams"; worked example has Blue stacking the second Earth on Red's first Earth on L2. | 8.4, p.23 |
| Own Earth repositioning | A team may reposition its own Earth if "there is no opponent's block on top". Placed Earth must not be interfered with by the opponent. | 3.5.5, p.12 |
| Earth on L2 from L1 | Only Sky placement on an L2 tower explicitly requires the BR to be on L2 (3.5.4). Nothing in 3.5, 4.3 or Sec. 6 mentions Earth placement from L1. There are no stairs between L1 and L2, so the BR climbs from anywhere on L1. | 3.5.4, p.12; Sec. 2 L2 entry p.9 |

## 2. Planner assumptions versus the text

| Option (default) | Text support |
|---|---|
| A1 `a1_mandate_allows_opponent_earth` = false | Contradicted. 3.5.7 says the team with its colour on top completed the tower even if the Earth below is the opponent's. |
| A2 `a2_stack_on_opponent_earth` = false | Contradicted for Shared Areas: 8.4 explicitly describes stacking on the opponent's Earth. Opponent-team spots are closed to us anyway (4.3). |
| A3 `a3_earth_on_l2_from_l1` = true | Ambiguous, leaning permitted: no text forbids it, and only Sky is restricted by 3.5.4. |
| `mandate_requires_own_sky` = false | Contradicted by the definition ("facing the correct team color") and 3.5.7. Own colour on top is needed for the tower to count for us. |

The mandate, once met, is permanent (3.6.2), so only the moment of reaching it depends on colour; later flips do not undo it.

## 3. Remaining ambiguity and strategy effect

- Whether a Complete Tower counts for the mandate at the moment of the TR's Mustika pickup if an opponent flip happened earlier: the text suggests yes it must be two standing towers of our colour at the time the mandate is first met; later changes are irrelevant (3.6.2). Residual question: is the check done by a referee, and when?
- `strategy_eval.md` Sec. 7 item 1: with own-Sky enforced, `lookahead` made 50 illegal `GetMustika` calls in 2000 runs, because the BR cannot see flipped Sky tops. Mean score 469.5 against 470.9 when colour is ignored, so the score cost is small; the problem is the illegal action (TR taking the Mustika early is a rule violation, 4.5.1).
- A1 = 1 gave +1 point (471.9 vs 470.9, not significant); A1 hardly matters for score.
- A2 = 1 gave 447.8 vs 470.9 for `lookahead` (P(mandate) 0.980 to 0.892), mechanism not investigated; weights would need re-tuning if A2 is set true.
- A3: no effect in any strategy tested.

## 4. Questions for the organisers (ready to submit)

Q1. Sec. 3.5.7 says the team whose Sky colour faces up is considered to have completed a tower, even if the Earth Blocks beneath were placed by the opponent. For the Sanctuary Mandate (3.6.1, 4.5.1): does a tower with one or two Earth Blocks placed by the opponent count as one of our two Complete Towers when our colour faces up? (Yes / No)

Q2. Sec. 3.6.1 and 4.5.1 require two Complete Towers "standing at the same time". Does a Complete Tower count towards our Mandate only while our team colour faces up on its Sky Block, so that an opponent flip (3.5.8) before the mandate is first met removes it from our count? (Yes / No)

Q3. Sec. 8.4 shows both teams stacking Earth Blocks in a Shared Area. May the BR place its first Earth Block on top of an opponent's single Earth Block in the L1 Shared Area or L2 Shared Area (so that the opponent's block is the foundation of our tower)? (Yes / No)

Q4. Sec. 3.5.4 requires the BR to be on L2 to place a Sky Block on an L2 tower. May the BR place an Earth Block on an L2 Building Spot while it is still on L1 (reaching up from L1 without entering L2)? (Yes / No)

Q5. Sec. 4.5.1: who decides that the Mandate is fulfilled before the TR retrieves the Mustika, and does the TR need a referee signal, or is the team responsible for judging it? (Referee signals / Team's responsibility / Other)

Q6. Sky Block colours: the rulebook says the Sky Block is red on one side and blue on the other. Which faces are coloured: (a) one face red and the opposite face blue with the four side faces in another colour, (b) the cube split in two halves (three faces red, three faces blue), or (c) something else? A drawing or photo would help. This decides whether a robot can tell the colour facing up by looking at the side faces of a tower top. (a / b / c)

Channel and date (verified on the official site): the News post of 2026-11-24 says technical questions are accepted starting 13 December 2026 (an earlier post of 2026-10-06 gave 31 October, superseded). The channel is the "Technical Inquiry" form on https://aburobocon2027.id/faq/ (up to three questions per submission, with an optional rule-number field, categories such as "Terms and definitions"). No deadline is published. FAQ 1 "will be announced shortly"; /technical/ still shows "To Be Confirmed". Since each submission takes three questions, send Q1 to Q3 first (Q1 and Q2 are the most important), Q4 and Q5 in a second submission.

## 5. Recommendation

- The text is clear on A1 (3.5.7) and A2 in Shared Areas (8.4), and fairly clear that own colour must face up for the tower to count (definition, 3.5.7). The current defaults A1 = false, A2 = false and `mandate_requires_own_sky` = false therefore do not match the text.
- Suggested value if the organisers confirm: A1 = true, A2 = true (Shared Areas only), `mandate_requires_own_sky` = true. Keep A3 = true (no text forbids it, no effect on score).
- Before switching `mandate_requires_own_sky` on, the BR needs a perception or confirm step on tower tops before `GetMustika`; otherwise the planner issues illegal actions (50 per 2000 runs). Re-tune weights after switching A2 (about -23 points for `lookahead` in the current model).
- Until the answers arrive, keep the current defaults for planning and run the alternatives as sweeps; the score differences are small except A2. Do not change code on the strength of this note alone; the questions above exist to remove the residual doubt.

Defaults applied (2026-12-10): A1 = true (3.5.7), A2 = true in shared areas only (8.4), `mandate_requires_own_sky` = true (3.5.7), A3 = true kept; the illegal GetMustika this causes is removed by `planner.shared_tower_last`, see `strategy_eval.md` section 11.

## URLs fetched (access date 2026-12-10)

- https://aburobocon2027.id/rulebook/
- https://aburobocon2027.id/download/833/ (Rulebook V1.1)
- https://aburobocon2027.id/download/837/ (Appendix V1.1)
- https://aburobocon2027.id/download/843/ (Redline V1.1)
- https://aburobocon2027.id/technical/
- https://aburobocon2027.id/faq/
- https://aburobocon2027.id/news/
- Web search for community discussion (no relevant 2027 results)
