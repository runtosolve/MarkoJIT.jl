# Smoke test of the merged package (v0.5.0, 2026-12-14): a standard Marko 36JIT at 40 ft under gravity and uplift,
# the two JoistDimensions tail-length forms, and the self-weight. Run with an environment that has MarkoJIT, e.g.
#   julia --project=<env> test/runtests.jl
using Test, MarkoJIT

const chord_xy = MarkoJIT.Geometry.get_chord_centerline_cross_section_coordinates()
const chord_dimensions = MarkoJIT.Geometry.ChordDimensions(t=0.061, centerline_cross_section_coordinates=[(chord_xy.X[i], chord_xy.Y[i]) for i in eachindex(chord_xy.X)], tab_hole_center_location=(Δx=56.0/25.4/2, Δy=2.48, Δz=1.73/2 + 0.061/2), seat_contact_depth=2.31, flange_punchout_width=1.734)
const diagonal_dimensions = MarkoJIT.Geometry.DiagonalDimensions(name=["16 gauge diagonal", "14 gauge diagonal", "12 gauge diagonal"], t=[0.061, 0.078, 0.105], B=fill(1 + 11/64, 3), H=fill(1 + 23/32, 3), R=fill(1/8 + 5/64, 3))
const bolt_properties = (name="SAE Grade 2", diameter=0.375, hole_diameter=0.394, Fnv=30.0)
const shield_plate_dimensions = (t=0.061, slotted_hole_edge_distance=0.59)
const bearing_seat_dimensions = MarkoJIT.Geometry.BearingSeatDimensions(t=0.105, flange_hole_center_locations=(Δx=[20.0, 45.0, 70.0] ./ 25.4, Δy=fill(-0.078/2, 3), Δz=zeros(3)), web_hole_center_locations=(Δx=[54.5, 104.5] ./ 25.4, Δy=fill(-28.0/25.4, 2), Δz=fill(24.7/25.4 - 0.078/2, 2)), height=99.0/25.4, num_webs=2)
const chord_splice_dimensions = (t=0.105, B=24.6/25.4, H=43.6/25.4, R=(3.0 + 2.7)/25.4)
const girder_dimensions = MarkoJIT.Geometry.Girder(top_flange_width=8.0, top_flange_thickness=1.0)
const girder_material_properties = (fy=36.0, fu=52.0)
const bearing_seat_weld_properties = (length=2.5, Fxx=60.0, t=1/8, num_lines=2)
const joist_material_properties = MarkoJIT.Properties.JoistMaterial(fy=36.0, fu=52.0, E=29500.0, ν=0.30)

function standard_36JIT(span_ft; load_direction=:gravity, design_code="AISI S100-24 ASD")
    joist_dimensions = MarkoJIT.Geometry.JoistDimensions(span_length=span_ft * 12.0, depth=35.44, node_spacing=48.0, bottom_chord_tail_length=12.0)
    n = MarkoJIT.Geometry.calculate_number_of_joist_diagonals(joist_dimensions.span_length, joist_dimensions.node_spacing)
    diagonal_sections = fill("14 gauge diagonal", n)
    diagonal_bracing = fill("braced", n)
    top_chord_connections = ["bearing seat"; fill("reinforced connection", n - 2); "bearing seat"]
    bottom_chord_connections = ["bearing seat"; fill("reinforced connection", n - 2); "bearing seat"]
    unbraced_lengths = (Lx=48.0, Ly=48.0)
    return MarkoJIT.Joist.evaluate_joist_span(design_code, joist_dimensions, chord_dimensions, diagonal_dimensions, bolt_properties, shield_plate_dimensions, diagonal_sections, diagonal_bracing, bearing_seat_dimensions, chord_splice_dimensions, girder_dimensions, girder_material_properties, bearing_seat_weld_properties, joist_material_properties, top_chord_connections, bottom_chord_connections, unbraced_lengths;
        load_direction, bottom_chord_unbraced_lengths=(Lx=96.0, Ly=96.0), seat_uplift_check=false)
end

@testset "MarkoJIT v0.5.0 (MarkoJIT + MarkoJITZigZag merge)" begin

    @testset "JoistDimensions tail lengths" begin
        a = MarkoJIT.Geometry.JoistDimensions(span_length=480.0, depth=35.44, node_spacing=48.0, bottom_chord_tail_length=12.0)
        b = MarkoJIT.Geometry.JoistDimensions(span_length=480.0, depth=35.44, node_spacing=48.0, bottom_chord_tail_length=(left=12.0, right=18.0))
        @test a.bottom_chord_tail_length == (left=12.0, right=12.0)
        @test b.bottom_chord_tail_length == (left=12.0, right=18.0)
    end

    gravity = standard_36JIT(40)
    uplift = standard_36JIT(40; load_direction=:uplift)

    @testset "gravity, 40 ft standard 36JIT" begin
        @test gravity.load_direction == :gravity
        @test 100.0 < gravity.design_load < 1000.0
        @test gravity.demand_to_capacity.max ≈ 1.0 / gravity.design_load
        @test "top chord compression" in gravity.demand_to_capacity.labels
        @test "bearing seat compression field end 1" in gravity.demand_to_capacity.labels
    end

    @testset "uplift, 40 ft standard 36JIT" begin
        @test uplift.load_direction == :uplift
        @test 50.0 < uplift.design_load < 1000.0
        @test "bottom chord compression" in uplift.demand_to_capacity.labels
        @test !("bearing seat bolts tension end 1" in uplift.demand_to_capacity.labels)   # seat_uplift_check = false
        @test uplift.strength.eRn_top_chord ≈ uplift.strength.chord_tensile_strength.eTn
    end

    @testset "self-weight" begin
        sw = gravity.self_weight
        @test sw.total ≈ sw.top_chord + sw.bottom_chord + sw.diagonals
        @test sw.top_chord ≈ sw.bottom_chord rtol = 0.15            # the bottom chord is shorter by the tails
        @test 5.0 < sw.top_chord + sw.bottom_chord < 6.0           # two chords, 0.877 in^2 each: 5.97 lbs/ft of chord length, less the short bottom chord
        @test 6.5 < sw.total < 7.5                                 # 7.0 lbs/ft; the Marko 36JIT span table says 8.1 with seats, splices, tabs, bolts
        @test MarkoJIT.Joist.superimposed_load(gravity; self_weight=8.1) ≈ gravity.design_load - 8.1
        @test uplift.self_weight.total ≈ sw.total
        @test MarkoJIT.Joist.superimposed_load(gravity) ≈ gravity.design_load - sw.total
        @test MarkoJIT.Joist.superimposed_load(uplift; dead_load_factor=0.6) ≈ uplift.design_load + 0.6 * sw.total
        println("40 ft 36JIT: W = ", round(gravity.design_load, digits=1), " lbs/ft gravity (", gravity.demand_to_capacity.controlling, "), ",
                round(uplift.design_load, digits=1), " lbs/ft uplift (", uplift.demand_to_capacity.controlling, "); self-weight ", round(sw.total, digits=2),
                " lbs/ft (chords ", round(sw.top_chord + sw.bottom_chord, digits=2), ", diagonals ", round(sw.diagonals, digits=2), ")")
    end

end
