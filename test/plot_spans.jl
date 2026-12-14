using .MarkoJIT, CairoMakie

chord_cross_section = MarkoJIT.Geometry.get_chord_centerline_cross_section_coordinates()

chord_dimensions = MarkoJIT.Geometry.ChordDimensions(t=0.061, centerline_cross_section_coordinates = [(chord_cross_section.X[i], chord_cross_section.Y[i]) for i in eachindex(chord_cross_section.X)], tab_hole_center_location = (Δx=56.0/25.4/2, Δy=2.48, Δz=1.73/2 + 0.061/2), seat_contact_depth = 2.31, flange_punchout_width=1.734);

bearing_seat_dimensions = MarkoJIT.Geometry.BearingSeatDimensions(t=0.105, flange_hole_center_locations = (Δx = [20.0/25.4, 45.0/25.4, 70.0/25.4], Δy = [-0.078/2, -0.078/2, -0.078/2], Δz = [0.0, 0.0, 0.0]), web_hole_center_locations = (Δx = [54.5/25.4, 104.5/25.4], Δy = [-28.0/25.4, -28.0/25.4], Δz = [24.7/25.4 - 0.078/2, 24.7/25.4 - 0.078/2]), height =99.0/25.4, num_webs=2);

girder_dimensions = MarkoJIT.Geometry.Girder(top_flange_width = 8.0, top_flange_thickness = 1.0);

joist_depth = 35.44   # 36JIT
node_spacing = 48.0
bottom_chord_tail_length = (left = 12.0, right = 24.0)

new_top_node_offset_from_right_end = 40  # distance (in) from the right end of the top chord to the manually-inserted top-chord diagonal node
new_bottom_node_offset_from_right_end = 10.0  # distance (in) from the right end of the bottom chord to the manually-inserted bottom-chord diagonal node

reference_spans_ft = [42]
span_lengths = reference_spans_ft .* 12.0

function feet_inches_string(len_in)
    ft = floor(Int, len_in/12)
    inch = round(len_in - ft*12, digits=2)
    return "$(ft)'-$(inch)\""
end

#automatically build diagonal connectivity from the chord node sequences:
#merge top and bottom chord nodes sorted by x, then connect adjacent nodes
#that sit on opposite chords with a diagonal member.
#the true joist-end tips (top_chord's first/last node) never carry a diagonal.
#the bottom chord's own tail-length anchors (its first and last node) are always
#removed; removing one either lets its former neighbors become naturally
#adjacent (if they're on opposite chords), or — if both former neighbors are
#on the same chord (the anchor was sandwiched between two same-side nodes) —
#splices in a connection from the nearest same-chord-as-the-anchor node
#further back, so the anchor's forward connection isn't lost.
#any other same-chord run left over (e.g. a manually-inserted node landing
#right next to an original one) has its first member bridge past the run to
#the next differing node, in addition to that neighbor's own normal edge.
#each endpoint is then offset off the chord node to the bolt-hole location:
#vertically to the typical bolt elevation, horizontally inset by Δx toward
#the diagonal's own centerline (matching Geometry.calculate_joist_diagonal_coordinates)
function build_diagonals_from_chords(top_chord, bottom_chord, chord_dimensions, joist_depth)

    Δx = chord_dimensions.tab_hole_center_location.Δx
    Δy = chord_dimensions.tab_hole_center_location.Δy

    interior_top_chord = top_chord[2:end-1]

    nodes = [(x = p[1], y = p[2], chord = :top) for p in interior_top_chord]
    append!(nodes, [(x = p[1], y = p[2], chord = :bottom) for p in bottom_chord])
    sort!(nodes, by = n -> n.x)

    diagonal_top = Tuple{Float64, Float64}[]
    diagonal_bottom = Tuple{Float64, Float64}[]

    function add_diagonal!(top_node, bottom_node)
        if top_node.x < bottom_node.x
            top_x = top_node.x + Δx
            bottom_x = bottom_node.x - Δx
        else
            top_x = top_node.x - Δx
            bottom_x = bottom_node.x + Δx
        end

        push!(diagonal_top, (top_x, -Δy))
        push!(diagonal_bottom, (bottom_x, -joist_depth + Δy))
    end

    #handle the bottom chord's own tail-length anchors before removing them
    anchor_xs = (bottom_chord[1][1], bottom_chord[end][1])
    for anchor_x in anchor_xs
        k = findfirst(n -> n.chord == :bottom && n.x == anchor_x, nodes)
        k === nothing && continue
        P = k > 1 ? nodes[k-1] : nothing
        S = k < length(nodes) ? nodes[k+1] : nothing
        if P !== nothing && S !== nothing && P.chord == S.chord
            #both former neighbors are on the same chord (opposite the anchor);
            #find the nearest bottom-chord node further back to take over
            Q = nothing
            for j in (k-2):-1:1
                if nodes[j].chord == :bottom
                    Q = nodes[j]
                    break
                end
            end
            if Q !== nothing
                top_node = S.chord == :top ? S : Q
                bottom_node = S.chord == :bottom ? S : Q
                add_diagonal!(top_node, bottom_node)
            end
        end
        #if P and S differ, do nothing here: removing the anchor makes them
        #naturally adjacent, and the normal pairing pass below connects them
    end

    nodes = filter(n -> !(n.chord == :bottom && (n.x == anchor_xs[1] || n.x == anchor_xs[2])), nodes)

    #bridge any remaining same-chord run's first member past the run
    i = 1
    while i < length(nodes)
        if nodes[i].chord == nodes[i+1].chord
            j = i + 1
            while j <= length(nodes) && nodes[j].chord == nodes[i].chord
                j += 1
            end
            if j <= length(nodes)
                top_node = nodes[i].chord == :top ? nodes[i] : nodes[j]
                bottom_node = nodes[i].chord == :bottom ? nodes[i] : nodes[j]
                add_diagonal!(top_node, bottom_node)
            end
        end
        i += 1
    end

    #normal adjacent, opposite-chord pairs
    for i in 1:length(nodes)-1
        if nodes[i].chord != nodes[i+1].chord
            top_node = nodes[i].chord == :top ? nodes[i] : nodes[i+1]
            bottom_node = nodes[i].chord == :bottom ? nodes[i] : nodes[i+1]
            add_diagonal!(top_node, bottom_node)
        end
    end

    #restore left-to-right order so diagonal indices read intuitively
    order = sortperm(1:length(diagonal_top), by = i -> (diagonal_top[i][1] + diagonal_bottom[i][1]) / 2)

    return (top = diagonal_top[order], bottom = diagonal_bottom[order])

end

max_span = maximum(span_lengths)

fig = Figure(size = (1800, 220*length(span_lengths)))

for (row, span_length) in enumerate(span_lengths)

    joist_dimensions = MarkoJIT.Geometry.JoistDimensions(span_length=span_length, depth=joist_depth, node_spacing=node_spacing, bottom_chord_tail_length=bottom_chord_tail_length);
    num_diagonals = MarkoJIT.Geometry.calculate_number_of_joist_diagonals(joist_dimensions.span_length, joist_dimensions.node_spacing)

    chord_section_properties = MarkoJIT.Properties.calculate_chord_section_properties(chord_dimensions)
    coords = MarkoJIT.Model.define_joist_model_coordinates(joist_dimensions, chord_section_properties, bearing_seat_dimensions, girder_dimensions, chord_dimensions)

    new_top_node_x = coords.top_chord[end][1] - new_top_node_offset_from_right_end
    new_bottom_node_x = coords.bottom_chord[end][1] - new_bottom_node_offset_from_right_end

    #insert the two new nodes into the chord flange node lists, at their correct sorted position
    y_top_chord = coords.top_chord[end][2]
    y_bottom_chord = coords.bottom_chord[end][2]

    insert_idx_top = findfirst(p -> p[1] > new_top_node_x, coords.top_chord)
    new_top_chord = [coords.top_chord[1:insert_idx_top-1]; (new_top_node_x, y_top_chord); coords.top_chord[insert_idx_top:end]]

    insert_idx_bottom = findfirst(p -> p[1] > new_bottom_node_x, coords.bottom_chord)
    new_bottom_chord = [coords.bottom_chord[1:insert_idx_bottom-1]; (new_bottom_node_x, y_bottom_chord); coords.bottom_chord[insert_idx_bottom:end]]

    #override the t2-t3 gap (bearing-seat offset node to the first typical panel point) to 43.0,
    #leaving every other top chord node untouched
    new_top_chord[2] = (new_top_chord[3][1] - 39.0, new_top_chord[2][2])

    #override the last top chord gap (bearing-seat offset node to the joist-end tip) to 3.0
    new_top_chord[end-1] = (new_top_chord[end][1] - 8.0, new_top_chord[end-1][2])

    #rebuild the diagonal connectivity automatically from the updated node sequence
    new_diagonals = build_diagonals_from_chords(new_top_chord, new_bottom_chord, chord_dimensions, joist_depth)

    coords = MarkoJIT.Geometry.Coordinates(diagonals = new_diagonals, top_chord = new_top_chord, bottom_chord = new_bottom_chord, top_of_girder = coords.top_of_girder)

    ax = Axis(fig[row, 1], aspect = DataAspect())
    hidedecorations!(ax)
    hidespines!(ax)

    for i in eachindex(coords.diagonals.top)
        top = coords.diagonals.top[i]
        bot = coords.diagonals.bottom[i]
        lines!(ax, [top[1], bot[1]], [top[2], bot[2]], color = :firebrick, linewidth = 2)
        diagonal_length = hypot(top[1] - bot[1], top[2] - bot[2])
        xm = (top[1] + bot[1]) / 2
        ym = (top[2] + bot[2]) / 2
        text!(ax, xm, ym, text = "$(i) ($(round(diagonal_length, digits=1)))", align = (:center, :center), fontsize = 10, color = :firebrick)
    end

    top_chord_x = [coords.top_chord[i][1] for i in eachindex(coords.top_chord)]
    top_chord_y = [coords.top_chord[i][2] for i in eachindex(coords.top_chord)]
    lines!(ax, top_chord_x, top_chord_y, color = :steelblue, linewidth = 4)

    bottom_chord_x = [coords.bottom_chord[i][1] for i in eachindex(coords.bottom_chord)]
    bottom_chord_y = [coords.bottom_chord[i][2] for i in eachindex(coords.bottom_chord)]
    lines!(ax, bottom_chord_x, bottom_chord_y, color = :steelblue, linewidth = 4)

    scatter!(ax, top_chord_x, top_chord_y, color = :black, markersize = 8)
    scatter!(ax, bottom_chord_x, bottom_chord_y, color = :black, markersize = 8)

    for i in eachindex(top_chord_x)
        text!(ax, top_chord_x[i], top_chord_y[i] + 1.0, text = "t$(i)", align = (:center, :bottom), fontsize = 10, color = :black)
    end

    for i in eachindex(bottom_chord_x)
        text!(ax, bottom_chord_x[i], bottom_chord_y[i] - 1.0, text = "b$(i)", align = (:center, :top), fontsize = 10, color = :black)
    end

    for i in 1:length(top_chord_x)-1
        spacing = hypot(top_chord_x[i+1] - top_chord_x[i], top_chord_y[i+1] - top_chord_y[i])
        xm = (top_chord_x[i] + top_chord_x[i+1]) / 2
        ym = (top_chord_y[i] + top_chord_y[i+1]) / 2
        text!(ax, xm, ym + 1.5, text = string(round(spacing, digits=1)), align = (:center, :bottom), fontsize = 10, color = :steelblue)
    end

    for i in 1:length(bottom_chord_x)-1
        spacing = hypot(bottom_chord_x[i+1] - bottom_chord_x[i], bottom_chord_y[i+1] - bottom_chord_y[i])
        xm = (bottom_chord_x[i] + bottom_chord_x[i+1]) / 2
        ym = (bottom_chord_y[i] + bottom_chord_y[i+1]) / 2
        text!(ax, xm, ym - 1.5, text = string(round(spacing, digits=1)), align = (:center, :top), fontsize = 10, color = :steelblue)
    end

    text!(ax, 2.0, 8.0, text = "span = $(feet_inches_string(span_length))   num_diagonals = $(num_diagonals)", align = (:left, :bottom), fontsize = 15)

    xlims!(ax, -6.0, max_span + 6.0)
    ylims!(ax, -joist_depth - 6.0, 14.0)

    println("span = ", Int(round(span_length/12)), " ft -> num_diagonals = ", num_diagonals, ", num top chord nodes = ", length(coords.top_chord), ", num bottom chord nodes = ", length(coords.bottom_chord))

end

figure_name = joinpath(@__DIR__, "reference_spans_geometry_edited.png")
save(figure_name, fig)
println("saved: ", figure_name)
