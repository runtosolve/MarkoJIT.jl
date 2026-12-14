# MarkoJIT.jl

Available strength of Marko JIT cold-formed steel joists (chords, diagonals, bolted connections, chord splices, bearing
seats) to AISI S100-16 or S100-24 (ASD / LRFD / LSD, `design_code` string), with a first-order InstaFrame.jl model of the
joist loaded by 1 lb/ft on the top chord. `Joist.evaluate_joist_span` returns a `JoistSpan` whose `design_load` is the
uniform load (lbs/ft) at which the first limit state reaches a demand-to-capacity of 1.0.

## v0.5.0 (2026-12-14): one package again

MarkoJITZigZag.jl (the Nucor project fork of November 2026) is merged back into this package; MarkoJITZigZag.jl is
archived and should not receive further changes. Everything the fork added is here:

* `load_direction = :gravity | :uplift` in `evaluate_joist_span` and `Model.run_joist_analysis_model` (uplift: top chord in
  tension, bottom chord in compression over `bottom_chord_unbraced_lengths`, seat welds under the resultant of chord force and
  reaction, optional seat-to-chord bolt tension / pull-over check with `seat_uplift_check`, `bolt_Fnt`, `bolt_head_width`).
* Custom geometry: `coordinates = ` a `Geometry.Coordinates` with `Model.define_joist_model_element_connectivity_general`
  (rigid links by nearest chord node), `support_top_chord_nodes`.
* Chord splice locations by distance from either end (`top_chord_splice_distance_from_left`, ... `_right`, bottom likewise).
* `bottom_chord_tail_length` as `(left = ..., right = ...)`; a single number still works and means the same tail at both ends.
* `chord_splice_washers`, `Strength.normalize_design_code`.

Kept from MarkoJIT v0.4.0 (not in the fork): `chord_Pcrℓ`, `chord_Pcrd` to pass chord buckling loads from an external
CUFSM run, and `SpanTables.generate_MAX_span_table_csv_with_unbraced_lengths`.

### Joist self-weight (new)

`JoistSpan.self_weight` = `(top_chord, bottom_chord, diagonals, total)` in lbs per foot of span, from the chord and
diagonal element lengths and areas of the frame model and a steel density of 0.2836 lbs/in^3 (`steel_density` keyword).
For a standard 40 ft 36JIT with 14 gauge diagonals it is 7.0 lbs/ft (chords 5.5, diagonals 1.5). Seats, splice plates,
tabs and bolts are not included; with them the Marko span table lists a "joist system selfweight" of 8.1 lbs/ft
(Raphael, 2026-12-04), so a project should use the span table value where one exists and the model value as the check.

The 1 lb/ft model load is the total load on the joist, so the self-weight has to come out of `design_load` before it is
compared with the superimposed loads of a project:

```julia
MarkoJIT.Joist.superimposed_load(joist_span)                                            # gravity: design_load - self_weight.total
MarkoJIT.Joist.superimposed_load(joist_span; self_weight = 8.1)                         # gravity with the span table value
MarkoJIT.Joist.superimposed_load(joist_span; dead_load_factor = 0.6, self_weight = 8.1)  # uplift:  design_load + 0.6 x 8.1
```

(Logan Pass 2026 handled this in the project script with the 8.1 lbs/ft of the span table; the function gives the same thing
from the model.)

## Tests

`test/runtests.jl` runs a standard 36JIT at 40 ft in gravity and uplift and checks the self-weight:

```
julia --project=<an environment with MarkoJIT> test/runtests.jl
```

The other files in `test/` are working scripts from earlier versions and are not maintained.
