English · [한국어](office-realism_KO.md)

# Office realism checklist

What a real open-plan office has, gathered from office design standards and archviz
practice, and how the office worlds of `libs/srf-simulator` (`OfficeWorld`, `CoworkingWorld`, the objects in
`srf_simulator/objects/`) cover it. `tests/simulator` runs robots in them. Use it when adding or reviewing objects.

## Sources

- Office design standards: [Nike open workspace](https://gps.standards.nike.com/corporate-offices-and-distribution-centers/space-types/open-workspace),
  [Red Hat assigned workstation](https://workyourway.redhat.com/en/workplace/space-types/workstation-assigned.html),
  [UCOP leadership office layouts](https://www.ucop.edu/building-administrative-services/_files/standard-leadership-office-layouts.pdf),
  [sftool green workspace](https://sftool.gov/explore/green-workspace/61)
- Archviz practice: [Poliigon, 7 tips](https://blog.poliigon.com/blog/7-tips-to-improve-architectural-visualizations),
  [Chaos, interior renderings](https://www.chaos.com/blog/top-10-tips-for-creating-wow-factor-interior-design-renderings),
  [D5, detailing](https://www.d5render.com/posts/detailing-architectural-rendering),
  [CGarchitect, 15 tips](https://www.cgarchitect.com/features/articles/6ae07fc2-photorealistic-architectural-rendering-15-tips-to-follow)
- Contact shadows / ambient occlusion: [GPU Gems 3, ch. 12](https://developer.nvidia.com/gpugems/GPUGems3/gpugems3_ch12.html),
  [Ambient occlusion (Wikipedia)](https://www.wikipedia.org/wiki/Ambient_occlusion)
- Reference photo for the coworking layout: Vecteezy "busy coworking office space"
  (licence forbids redistribution; kept outside the repository, used by eye only)

## Checklist

| Real office | Note | Status |
|---|---|---|
| Rows of desks, some curved clusters | | yes |
| Ergonomic task chairs (5-star base, casters, curved back, armrests) | | yes |
| Dual monitors, often on height-adjustable monitor arms | | to do: monitor arms |
| Acoustic desk dividers (screens between facing desks) | | partly: floor-standing partitions beside the desks (`OfficeWorld`); to do: screens on the desk |
| Cables hidden in desk trays/spines; floor box about every 4 workstations | some loose cables are realistic | yes: floor boxes with loose cables (`CoworkingWorld`), trays under about half of the desks (seed) |
| Wall junction boxes / outlets | | to do: wall outlets, switches |
| Light acoustic ceiling tiles on a grid; suspended fixtures ≥ 18 in below ceiling | | yes |
| Sprinklers, smoke detectors, exit signs, speakers, diffusers | | yes |
| Baseboards / trim at every wall, column and door | missing trim makes a scene look fake | yes, except some columns (seed) |
| Doors with frames and handles | | yes (hinged, physical) |
| Plants, personal items, paper, mugs | purposeful, not random | yes |

## Rendering rules

- Lighting first: ceiling point lights, daylight from windows, sky/ground ambient. Light sources must stay consistent.
- Contact shadows wherever surfaces meet (floor under furniture, wall bases, column bases); without them objects look cut out and pasted on.
- Every surface has a texture (colour + normal + roughness). No flat-colour parts.
- Avoid visible tiling: vary texture offset and rotation per object (seed).
- Wear goes on edges first (chips, scuffs, peeled paint), lightly; too much looks dirty.
- Nothing is perfectly aligned: positions and angles drift a little (world seed), objects tilt and drawers stay ajar.
