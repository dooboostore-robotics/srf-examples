English · [한국어](BINS_KO.md)

# Rules for labeling bins (labels_bins.jsonl)

Written before looking at the photos (2026-12-24). Whoever labels does not open the answers of the two models (scores.json · report.html · prediction images).

- **Target**: only bins (bin_can · bin_pet · bin_paper), all 64 photos looked at again from the start. Objects · ignore are carried over from labels.jsonl unchanged.
- **What gets a label**: bins of which more than 30 % of the whole outside is visible (MIN_RATIO in data.py). Outside the image · hidden by the gripper · hidden by another object all count as not visible. The share is judged by eye and written in visible_ratio.
- **Box**: an upright box around the whole visible body (side walls · back wall · rim of the opening). Where the image cuts it off, only up to the image edge, without guessing beyond. An end hidden by the gripper · an object also only as far as it is visible.
- **Class**: read from that photo. The tag number (30 · 31 · 32) · the sign (how=tag, sign), or else the fixed order next to a bin in the same photo whose class was read (how=order). If neither works, unknown.
- **Left out of the scoring**: unknown, less than 30 % visible, not certain to be a bin → position and reason in ignore_bins. Used for **bin answers only** (in ignore, it would also drop the object answers at that place).
- The original labels.jsonl is not changed.

## Added after looking at the photos

- **how=tag_part**: the tag is cut off or covered and the detector cannot read it, but laid beside a whole tag from another photo, the visible pattern fits only one.
- **how=tag_bit**: only a few px of the bottom row of the tag are visible (lines 58 · 60 · 63, counted from 0). The pattern fits only one, but it is weaker than tag_part. order_bit is an order that relies on it (58).
- Why line 11 was corrected from PET to can: the visible right part of the tag (dot at the top right, bar at the bottom) is the same as that part of a whole 30 (lines 40 · 56) and different from 31 · 32. It is also the same pattern as the tag to the right of the 31 that the detector read in lines 20 · 21.
- The can bin hidden by a pillar in line 9 is at the same place as the original ignore, so it got no label (answers there are already left out).
- Thin pieces in ignore_bins were widened to 10 px on the short side, because half of the answer's box must lie inside for it to be left out.
- **how=count3**: the tags cannot be read, but all three bins are visible. In every photo where two or more tags were read, the order from the left was paper · PET · can, so they were labeled in that order. They can be scored separately from tag.
- sign was used nowhere. why in ignore_bins: unknown (class not known) · small (less than 30 %).
- The 6 unknown places have neither a tag nor a neighbor that was read. Some could be guessed from the corner of the room, but the rules do not have that, so they got no label.
- Around 30 % (judged by eye, so opinions may differ; lines counted from 0): paper in 1, 0.32 (labeled); paper in 8 · PET in 53 (left out).
- The README was read before labeling (total scores, and the hint "the class in line 11 seems wrong"). The models' answers for each place were not looked at.
