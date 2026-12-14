module Joist

using Parameters, InstaFrame, SectionProperties, Serialization 
using ..Properties, ..Geometry, ..Strength, ..Model, ..MarkoJIT

@with_kw struct Inputs

    design_code::String
    joist_dimensions::MarkoJIT.Geometry.JoistDimensions
    chord_dimensions::MarkoJIT.Geometry.ChordDimensions
    diagonal_dimensions::MarkoJIT.Geometry.DiagonalDimensions
    bolt_properties::NamedTuple{(:name, :diameter, :hole_diameter, :Fnv), Tuple{String, Float64, Float64, Float64}}
    shield_plate_dimensions::NamedTuple{(:t, :slotted_hole_edge_distance), Tuple{Float64, Float64}}
    diagonal_sections::Vector{String}
    diagonal_bracing::Vector{String}
    bearing_seat_dimensions::MarkoJIT.Geometry.BearingSeatDimensions
    chord_splice_dimensions::NamedTuple{(:t, :B, :H, :R), Tuple{Float64, Float64, Float64, Float64}}
    chord_splice_locations::NamedTuple{(:top, :bottom), Tuple{Vector{Float64}, Vector{Float64}}}
    girder_dimensions::MarkoJIT.Geometry.Girder
    girder_material_properties::NamedTuple{(:fy, :fu), Tuple{Float64, Float64}}
    bearing_seat_weld_properties::NamedTuple{(:length, :Fxx, :t, :num_lines), Tuple{Float64, Float64, Float64, Int64}}
    joist_material_properties::MarkoJIT.Properties.JoistMaterial
    top_chord_connections::Vector{String}
    bottom_chord_connections::Vector{String}

end

@with_kw struct ComponentDemands

    diagonals::Vector{Float64}
    top_chord::Vector{Float64}
    bottom_chord::Vector{Float64}
    top_chord_splice::Vector{Float64}
    bottom_chord_splice::Vector{Float64}
    bearing_seat_weld::Vector{Float64}
    bearing_seat_compression_field::Vector{Float64}
    bearing_seat_chord_connection::Vector{Float64}
    bearing_seat_uplift::Vector{Float64} = Float64[]              # :uplift only, uplift reaction per end (kips per lb/ft)
    bearing_seat_uplift_detail::Any = nothing                     # :uplift only, per end: bolt tension and shear per lb/ft, W at tension only / combined

end


@with_kw struct DemandToCapacity

    diagonals::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Vector{Float64}, Int64, Float64}}
    top_chord_connections::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Vector{Float64}, Int64, Float64}}
    bottom_chord_connections::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Vector{Float64}, Int64, Float64}}
    top_chord::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Vector{Float64}, Int64, Float64}}
    bottom_chord::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Vector{Float64}, Int64, Float64}}
    top_chord_splice::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Vector{Float64}, Int64, Float64}} 
    bottom_chord_splice::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Vector{Float64}, Int64, Float64}}
    bearing_seat_weld_1::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}}
    bearing_seat_weld_2::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}}
    bearing_seat_compression_field_1::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}}
    bearing_seat_compression_field_2::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}}
    bearing_seat_chord_connection_1::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}}
    bearing_seat_chord_connection_2::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}}
    joist_deflection::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}}
    bearing_seat_uplift_1::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}} = (DC=NaN, max_location=1, max_DC=NaN)   # :uplift only
    bearing_seat_uplift_2::NamedTuple{(:DC, :max_location, :max_DC), Tuple{Float64, Int64, Float64}} = (DC=NaN, max_location=1, max_DC=NaN)

    all::Vector{Float64}
    labels::Vector{String}
    max::Float64
    controlling::String
    failure_location::Int64

end

@with_kw struct JoistSpan

    inputs::Inputs
    properties::MarkoJIT.Properties.Section
    end_types::Tuple{Float64, Float64}
    model::InstaFrame.Model
    strength::Strength.Components
    deflection::Float64
    demand::ComponentDemands
    demand_to_capacity::DemandToCapacity
    limit_state_loads::Vector{Tuple{String, Float64}}
    design_load::Float64
    load_direction::Symbol = :gravity
    self_weight::NamedTuple{(:top_chord, :bottom_chord, :diagonals, :total), NTuple{4, Float64}} = (top_chord = NaN, bottom_chord = NaN, diagonals = NaN, total = NaN)   # lbs/ft of span (calculate_self_weight)

end

function calculate_chord_splice_DC(element_type, model, chord_splice_location, eRn_chord_splice, chord_demand, joist)

    chord_elements = findall(element->element==element_type, model.inputs.element.cross_section)

    chord_element_index = Vector{Int}(undef, 0)

    joist_ends = MarkoJIT.Geometry.define_joist_ends(joist.span_length, joist.node_spacing)
    for i in eachindex(chord_splice_location)

        if element_type == "top chord"
            chord_element_index_all = findall(location->location<chord_splice_location[i], cumsum(model.properties.L[chord_elements]))
        elseif element_type == "bottom chord"
            chord_element_index_all = findall(location->location<chord_splice_location[i], cumsum(model.properties.L[chord_elements]) .+ (joist_ends[1] - joist.node_spacing/2 - joist.bottom_chord_tail_length.left))
            # print(chord_element_index_all[end]+1)
        end

        if !isempty(chord_element_index_all)
            chord_element_index = push!(chord_element_index, chord_element_index_all[end]+1)  #need +1 here to land in the correct chord element 
        end
    end



    if isempty(chord_element_index)
        chord_splice_DC = calculate_demand_to_capacity([0.0], eRn_chord_splice) #no splice
        splice_chord_demands = [0.0]   #placeholder demand to match the placeholder DC above
    else
        chord_splice_DC = calculate_demand_to_capacity(abs.(chord_demand[chord_element_index])./1000, eRn_chord_splice)
        splice_chord_demands = chord_demand[chord_element_index]
    end

    return chord_splice_DC, splice_chord_demands

end

function calculate_demand_to_capacity(demand, capacity)

    DC = demand ./ capacity
    max_DC_location = argmax(DC)
    max_DC = maximum(DC)

    DC_details = (DC=DC, max_location=max_DC_location, max_DC = max_DC)

    return DC_details

end


function resolve_chord_splice_locations(default_locations, distance_from_left, distance_from_right, span_length)

    if isnothing(distance_from_left) && isnothing(distance_from_right)
        return default_locations
    end

    locations = Float64[]

    if !isnothing(distance_from_left)
        append!(locations, Float64.(vcat(distance_from_left)))
    end

    if !isnothing(distance_from_right)
        append!(locations, span_length .- Float64.(vcat(distance_from_right)))
    end

    return locations

end


"""
    calculate_self_weight(model, span_length; density = 0.2836)

Joist self-weight in lbs per foot of span from the frame model: the chord and diagonal element lengths (model.properties.L, in.)
times their cross-section areas (model.properties.A, in^2) times the steel density (lbs/in^3, 0.2836 = 490 pcf). The rigid
links and the top-of-girder elements are not steel and are left out. Seats, splice plates, tabs and bolts are not included:
for a standard 40 ft 36JIT with 14 gauge diagonals the chords + diagonals come to 7.0 lbs/ft (chords 5.5, diagonals 1.5),
against the 8.1 lbs/ft "joist system selfweight" of the Marko span table (Raphael 2026-12-04), which includes the hardware.

The frame model loads the top chord with 1 lb/ft, so the design_load of a JoistSpan is the total uniform load the joist
carries, the self-weight included: see superimposed_load.
"""
function calculate_self_weight(model, span_length; density = 0.2836)

    section = model.inputs.element.cross_section
    weight(label) = sum(model.properties.L[i] * model.properties.A[i] for i in eachindex(section) if section[i] == label; init = 0.0) * density
    diagonal_labels = setdiff(unique(section), ["top chord", "bottom chord", "top of girder", "rigid"])
    top_chord = weight("top chord") / (span_length / 12)
    bottom_chord = weight("bottom chord") / (span_length / 12)
    diagonals = sum(weight(label) for label in diagonal_labels; init = 0.0) / (span_length / 12)

    return (top_chord = top_chord, bottom_chord = bottom_chord, diagonals = diagonals, total = top_chord + bottom_chord + diagonals)

end


"""
    superimposed_load(joist_span; dead_load_factor = 1.0, self_weight = joist_span.self_weight.total)

The uniform load the joist can carry on top of its own weight, lbs/ft: design_load - dead_load_factor * self_weight for
gravity, where the self-weight uses up part of the available strength, and design_load + dead_load_factor * self_weight
for uplift, where the self-weight relieves the net uplift (dead_load_factor = 0.6 for the ASD uplift combination 0.6 D + 0.6 W).
self_weight defaults to the chords + diagonals of the model; pass the span table value (8.1 lbs/ft for the 36JIT, seats,
splices, tabs and bolts included) to match the Marko tables.
"""
function superimposed_load(joist_span; dead_load_factor = 1.0, self_weight = joist_span.self_weight.total)

    sign = joist_span.load_direction == :uplift ? 1.0 : -1.0

    return joist_span.design_load + sign * dead_load_factor * self_weight

end


function evaluate_joist_span(design_code, joist_dimensions, chord_dimensions, diagonal_dimensions, bolt_properties, shield_plate_dimensions, diagonal_sections, diagonal_bracing, bearing_seat_dimensions, chord_splice_dimensions,  girder_dimensions, girder_material_properties, bearing_seat_weld_properties, joist_material_properties, top_chord_connections, bottom_chord_connections, unbraced_lengths; coordinates=nothing, support_top_chord_nodes=nothing,
    top_chord_splice_distance_from_left = nothing, top_chord_splice_distance_from_right = nothing,
    bottom_chord_splice_distance_from_left = nothing, bottom_chord_splice_distance_from_right = nothing,
    chord_splice_washers::Bool = false,
    load_direction::Symbol = :gravity, bottom_chord_unbraced_lengths = unbraced_lengths, bolt_Fnt = nothing, bolt_head_width = nothing,
    seat_uplift_check::Bool = true, chord_Pcrℓ = nothing, chord_Pcrd = nothing, steel_density::Float64 = 0.2836)

    # chord_Pcrℓ, chord_Pcrd (kips): chord local / distortional buckling loads that replace the package's CUFSM search (MarkoJIT v0.4.0)
    # steel_density (lbs/in^3): for the joist self-weight (calculate_self_weight), 0.2836 = 490 pcf

    # seat_uplift_check = false (uplift only): the seat-to-chord bolts in tension / sheet pull-over are not included as a limit state

    # load_direction = :gravity (default; top chord in compression, bottom chord in tension, the seats bear on the girder) or
    # :uplift (the same 1 lb/ft load upward on the top chord: top chord in tension, bottom chord in compression over
    # bottom_chord_unbraced_lengths, the seat welds carry the resultant of the chord force and the uplift reaction, and the
    # seat-to-chord bolts carry the uplift reaction in tension combined with the chord shear; bolt_Fnt (ksi) and
    # bolt_head_width (in.) are required for the bolt tension and the sheet pull-over).
    load_direction in (:gravity, :uplift) || error("load_direction must be :gravity or :uplift, got $load_direction")
    uplift = load_direction == :uplift
    if uplift && seat_uplift_check
        (bolt_Fnt === nothing || bolt_head_width === nothing) && error("load_direction = :uplift needs bolt_Fnt and bolt_head_width")
    end

    # design_code selects the AISI S100 edition and method, e.g. "AISI S100-16 ASD" or "AISI S100-24 ASD" (see DesignCode.jl)
    # chord_splice_washers = true: washers under both bolt head and nut at the chord splices (mf = 1.00, Table J3.3.1-2)
    MarkoJIT.DesignCode.spec(design_code)


    joist_end_types = MarkoJIT.Geometry.define_joist_ends(joist_dimensions.span_length, joist_dimensions.node_spacing)

    ####calculate section properties

    #chord section properties
    chord_section_properties = MarkoJIT.Properties.calculate_chord_section_properties(chord_dimensions)

    #diagonal section properties
    diagonal_section_geometry = [MarkoJIT.Geometry.define_diagonal_cross_section_geometry(diagonal_dimensions.B[i], diagonal_dimensions.H[i], diagonal_dimensions.R[i], diagonal_dimensions.t[i]) for i in eachindex(diagonal_dimensions.t)]

    diagonal_section_properties = [SectionProperties.open_thin_walled(diagonal_section_geometry[i].centerline_node_XY, fill(diagonal_dimensions.t[i], length(diagonal_section_geometry[i].centerline_node_XY)-1)) for i in eachindex(diagonal_dimensions.t)]


    properties = MarkoJIT.Properties.Section(chord=chord_section_properties, diagonals=diagonal_section_properties)


    #define joist geometry: use the standard generator (and its matching fixed-index
    #connectivity builder) unless custom coordinates are supplied, in which case use
    #the position-based general connectivity builder instead
    if coordinates === nothing
        coordinates = Model.define_joist_model_coordinates(joist_dimensions, chord_section_properties, bearing_seat_dimensions, girder_dimensions, chord_dimensions)
        element_connectivity, elements_by_component, element_labels = Model.define_joist_model_element_connectivity(coordinates)
    else
        element_connectivity, elements_by_component, element_labels = Model.define_joist_model_element_connectivity_general(coordinates; support_top_chord_nodes=support_top_chord_nodes)
    end

    elements_by_section, element_sections = Model.define_element_types(elements_by_component, diagonal_sections)

    #chord splices
    # X_top_chord = [coordinates.top_chord[i][1] for i in eachindex(coordinates.top_chord)]
    # X_bottom_chord = [coordinates.bottom_chord[i][1] for i in eachindex(coordinates.bottom_chord)]
    # chord_splice_locations = MarkoJIT.Geometry.define_chord_splice_locations(joist_dimensions.span_length, joist_dimensions.node_spacing, joist_dimensions.bottom_chord_tail_length, X_top_chord, X_bottom_chord)
    default_chord_splice_locations = MarkoJIT.Geometry.define_chord_splice_locations(joist_dimensions.span_length)
    chord_splice_locations = (
        top = resolve_chord_splice_locations(default_chord_splice_locations.top, top_chord_splice_distance_from_left, top_chord_splice_distance_from_right, joist_dimensions.span_length),
        bottom = resolve_chord_splice_locations(default_chord_splice_locations.bottom, bottom_chord_splice_distance_from_left, bottom_chord_splice_distance_from_right, joist_dimensions.span_length),
    )
  
    #collect inputs 
   inputs = Inputs(design_code, joist_dimensions, chord_dimensions, diagonal_dimensions, bolt_properties, shield_plate_dimensions, diagonal_sections, diagonal_bracing, bearing_seat_dimensions, chord_splice_dimensions,  chord_splice_locations, girder_dimensions, girder_material_properties, bearing_seat_weld_properties, joist_material_properties, top_chord_connections, bottom_chord_connections)


    #define structural model 
    model = Model.run_joist_analysis_model(coordinates, element_connectivity, elements_by_component, element_labels, diagonal_dimensions, diagonal_section_properties, chord_section_properties, diagonal_sections; load_direction)


    ########
    #### calculate diagonal strengths 

    #tension 

    diagonal_tensile_strength = Strength.calculate_all_diagonal_tensile_strengths(diagonal_sections, diagonal_dimensions, diagonal_section_properties, joist_material_properties, bolt_properties.hole_diameter, design_code)


    #compression 

    #diagonal cross-section local buckling properties 
    Pcrℓ_diagonal, diagonal_local_buckling = MarkoJIT.Properties.calculate_diagonal_local_buckling_load(diagonal_section_geometry, diagonal_dimensions, joist_material_properties)

    # Pcrℓ_diagonal = deserialize("/Users/crismoen/.julia/dev/MarkoJIT/assets/diagonal_Pcrl")
    # diagonal_section_local_buckling = deserialize("/Users/crismoen/.julia/dev/MarkoJIT/assets/diagonal_section_local_buckling")


    #diagonal global buckling 
    Pcre_diagonal, diagonal_global_buckling, Lu = Strength.calculate_diagonal_global_buckling(model, diagonal_sections, diagonal_bracing, diagonal_dimensions, diagonal_section_geometry, joist_material_properties)


    #diagonal compressive strength 
    diagonal_compressive_strength = Strength.calculate_all_diagonal_compressive_strengths(diagonal_sections, diagonal_dimensions, Lu, Pcre_diagonal, diagonal_global_buckling, Pcrℓ_diagonal, diagonal_local_buckling, diagonal_section_properties, joist_material_properties.fy, design_code)

    ####chord strength
    # the compression chord: the top chord (gravity) over unbraced_lengths, the bottom chord (uplift) over bottom_chord_unbraced_lengths
    # chord_Pcrℓ / chord_Pcrd are only passed when given, so that a project script may still replace
    # calculate_chord_compressive_strength with an @eval method without keyword arguments (Winchester / Logan Pass 2026)
    chord_buckling_kw = (; (k => v for (k, v) in pairs((Pcrℓ = chord_Pcrℓ, Pcrd = chord_Pcrd)) if v !== nothing)...)
    chord_compressive_strength = Strength.calculate_chord_compressive_strength(chord_section_properties, joist_material_properties, design_code, uplift ? bottom_chord_unbraced_lengths : unbraced_lengths, chord_dimensions; chord_buckling_kw...)

    #chord tensile strength 
    chord_tensile_strength = Strength.calculate_chord_tensile_strength(chord_section_properties, chord_dimensions, joist_material_properties, design_code)

    #chord splice 
    chord_splice_strength = Strength.calculate_chord_splice_strength(bolt_properties.diameter, bolt_properties.Fnv, joist_material_properties.fu, design_code, chord_splice_dimensions.t, chord_dimensions.t; washers = chord_splice_washers)

    #bearing seat weld strength 
    bearing_seat_weld_strength = Strength.calculate_bearing_seat_weld_strength(bearing_seat_weld_properties, bearing_seat_dimensions, joist_material_properties, girder_dimensions, girder_material_properties, design_code)

    #bearing seat compression field strength
    bearing_seat_compression_field_strength = Strength.calculate_bearing_seat_compression_field_strength(joist_material_properties, bearing_seat_dimensions, design_code)

    #bearing seat top chord connection 
    # joist_ends = MarkoJIT.Geometry.define_joist_ends(joist_dimensions.span_length, joist_dimensions.node_spacing)
    # if joist_ends
    # num_bolts = 4
    bearing_seat_chord_connection_strengths = Strength.calculate_bearing_seat_chord_connection_strength(joist_dimensions, bolt_properties, joist_material_properties, design_code, bearing_seat_dimensions, chord_dimensions)

    #bearing seat to chord bolts in tension (uplift only)
    bearing_seat_uplift_strengths = (uplift && seat_uplift_check) ? Strength.calculate_bearing_seat_uplift_strength(joist_dimensions, bolt_properties, bolt_Fnt, bolt_head_width, joist_material_properties, design_code, bearing_seat_dimensions, chord_dimensions) : nothing
    # bearing_seat_chord_connection_strength = Strength.calculate_bolted_connection_strength(bolt_properties.diameter, bolt_properties.Fnv, joist_material_properties.fu, design_code, bearing_seat_dimensions.t, chord_dimensions.t, num_bolts)

    #calculate top chord connection strengths 
    top_chord_connection_strengths = Strength.calculate_connection_strength_series(top_chord_connections, diagonal_sections, diagonal_dimensions, bolt_properties, joist_material_properties, design_code, bearing_seat_dimensions, shield_plate_dimensions, chord_dimensions)

    #calculate bottom chord connection strengths 
    bottom_chord_connection_strengths = Strength.calculate_connection_strength_series(bottom_chord_connections, diagonal_sections, diagonal_dimensions, bolt_properties, joist_material_properties, design_code, bearing_seat_dimensions, shield_plate_dimensions, chord_dimensions)



    #calculate diagonal demands
    diagonal_elements = findall(element->element==1, occursin.("diagonal", model.inputs.element.cross_section))
    diagonal_demands = [model.solution.forces[diagonal_elements[i]][7] for i in eachindex(diagonal_elements)]

    #calculate diagonal strength 
    eRn_diagonals = Vector{Float64}(undef, length(diagonal_elements))
    for i in eachindex(diagonal_elements)

        if diagonal_demands[i] > 0.0  #tension 

            eRn_diagonals[i] = diagonal_tensile_strength[i].eTn

        else diagonal_demands[i] < 0.0

            eRn_diagonals[i] = diagonal_compressive_strength[i].ePnℓ

        end

    end

    diagonal_DC = calculate_demand_to_capacity(abs.(diagonal_demands)/1000, eRn_diagonals)

    eRn_top_chord_connections = [top_chord_connection_strengths[i].eRn for i in eachindex(top_chord_connection_strengths)]
    top_chord_connection_DC = calculate_demand_to_capacity(abs.(diagonal_demands)/1000, eRn_top_chord_connections)

    eRn_bottom_chord_connections = [bottom_chord_connection_strengths[i].eRn for i in eachindex(bottom_chord_connection_strengths)]
    bottom_chord_connection_DC = calculate_demand_to_capacity(abs.(diagonal_demands)/1000, eRn_bottom_chord_connections)


    eRn_top_chord = uplift ? chord_tensile_strength.eTn : chord_compressive_strength.ePn      # top chord: compression (gravity) or tension (uplift)
    top_chord_elements = findall(element->element==1, occursin.("top chord", model.inputs.element.cross_section))
    top_chord_compression_demand = [model.solution.forces[top_chord_elements[i]][7] for i in eachindex(top_chord_elements)]
    top_chord_compression_DC = calculate_demand_to_capacity(abs.(top_chord_compression_demand)./1000, fill(eRn_top_chord, length(top_chord_compression_demand)))

    eRn_bottom_chord = uplift ? chord_compressive_strength.ePn : chord_tensile_strength.eTn   # bottom chord: tension (gravity) or compression (uplift)
    bottom_chord_elements = findall(element->element==1, occursin.("bottom chord", model.inputs.element.cross_section))
    bottom_chord_tension_demand = [model.solution.forces[bottom_chord_elements[i]][7] for i in eachindex(bottom_chord_elements)]
    bottom_chord_tension_DC = calculate_demand_to_capacity(abs.(bottom_chord_tension_demand)./1000, fill(eRn_bottom_chord, length(bottom_chord_tension_demand)))

    eRn_chord_splice = chord_splice_strength.eRn

    # top_chord_elements = findall(element->element=="top chord", model.inputs.element.cross_section)
    # chord_element_index = findall(location->location<chord_splice_dimensions.location, cumsum(model.properties.L[top_chord_elements]))
    
    # if isempty(chord_element_index)
    #     top_chord_splice_DC = calculate_demand_to_capacity(0.0, eRn_chord_splice)  #no splice 
    # else
    #     top_chord_splice_DC = calculate_demand_to_capacity(abs.(top_chord_compression_demand[chord_element_index[end]])./1000, eRn_chord_splice)
    # end

    bottom_chord_splice_DC, bottom_chord_splice_demand = calculate_chord_splice_DC("bottom chord", model, chord_splice_locations.bottom, eRn_chord_splice, bottom_chord_tension_demand, joist_dimensions)
    top_chord_splice_DC, top_chord_splice_demand = calculate_chord_splice_DC("top chord", model, chord_splice_locations.top, eRn_chord_splice, top_chord_compression_demand, joist_dimensions)


    top_of_girder_elements = findall(element->element==1, occursin.("top of girder", model.inputs.element.cross_section))
    reactions = [abs.(model.solution.forces[top_of_girder_elements[1]][1])./1000, abs.(model.solution.forces[top_of_girder_elements[2]][1])./1000]   # vertical reaction at each seat, kips per lb/ft
    seat_chord_forces = [abs.(top_chord_compression_demand[2])./1000, abs.(top_chord_compression_demand[end-1])./1000]   # top chord force next to each seat, kips per lb/ft
    #gravity: all of the top chord force is carried by the weld in longitudinal shear (pinned-pinned condition); the reaction bears on the girder
    #uplift: the weld carries the resultant of the chord force (longitudinal shear) and the uplift reaction (pull-off), checked against the longitudinal weld strength
    bearing_seat_weld_demands = uplift ? [hypot(seat_chord_forces[k], reactions[k]) for k in 1:2] : seat_chord_forces
    eRn_bearing_seat_weld = bearing_seat_weld_strength.eRn
    bearing_seat_weld_DC_1 = calculate_demand_to_capacity(bearing_seat_weld_demands[1], eRn_bearing_seat_weld)
    bearing_seat_weld_DC_2 = calculate_demand_to_capacity(bearing_seat_weld_demands[2], eRn_bearing_seat_weld)

    eRn_bearing_compression_field = bearing_seat_compression_field_strength.eRn
    bearing_seat_compression_field_DC_1 = calculate_demand_to_capacity(abs.(model.solution.forces[top_of_girder_elements[1]][1])./1000, eRn_bearing_compression_field)
    bearing_seat_compression_field_DC_2 = calculate_demand_to_capacity(abs.(model.solution.forces[top_of_girder_elements[2]][1])./1000, eRn_bearing_compression_field)

    eRn_bearing_seat_chord_connections = [bearing_seat_chord_connection_strengths[1].eRn, bearing_seat_chord_connection_strengths[2].eRn]
    bearing_seat_chord_connection_DC_1 = calculate_demand_to_capacity(abs.(model.solution.forces[top_chord_elements[2]][1])./1000, bearing_seat_chord_connection_strengths[1].eRn)
    bearing_seat_chord_connection_DC_2 = calculate_demand_to_capacity(abs.(model.solution.forces[top_chord_elements[end-1]][1])./1000, bearing_seat_chord_connection_strengths[2].eRn)



    # bearing_seat_weld_demands = [abs.(model.solution.reactions[1][1])./1000, abs.(model.solution.reactions[2][1])./1000]
  
    bearing_seat_compression_field_demands = reactions

    #bearing seat to chord bolts under uplift: tension from the reaction combined with the shear from the chord force,
    #Appendix A Eqs. J3.4-1 and J3.4-2 (ASD): per bolt f_t = T/Ab <= F'nt/Ω with F'nt = 1.3 Fnt - (Ω Fnt / Fnv) f_v <= Fnt, and
    #the pull-over of the chord sheet (J4.4.2). Both demands scale with W, so the allowable load of the end is the smaller of
    #W_tension = eRn / V (tension only, bolt tension or pull-over) and W_combined = 1.3 Fnt / (Ω (T1/Ab + Fnt f_v1 / Fnv)) per lb/ft.
    bearing_seat_uplift_demands = Float64[]
    bearing_seat_uplift_detail = NamedTuple[]
    eRn_bearing_seat_uplift = Float64[]
    bearing_seat_uplift_DC = NamedTuple[]
    if uplift && seat_uplift_check
        for k in 1:2
            u = bearing_seat_uplift_strengths[k]
            V = reactions[k]; H = seat_chord_forces[k]
            T1 = V / u.num_bolts                      # tension per bolt, kips per lb/ft
            fv1 = H / u.num_bolts / u.Ab              # shear stress per bolt, ksi per lb/ft
            W_tension = u.eRn / V
            W_combined = 1.3 * u.Fnt / (u.Omega_bolt * (T1 / u.Ab + u.Fnt * fv1 / u.Fnv))
            W_allow = min(W_tension, W_combined)
            Fnt_prime = min(1.3 * u.Fnt - u.Omega_bolt * u.Fnt / u.Fnv * fv1 * W_allow, u.Fnt)
            push!(bearing_seat_uplift_demands, V)
            push!(eRn_bearing_seat_uplift, u.eRn)
            push!(bearing_seat_uplift_detail, (reaction=V, chord_force=H, T1=T1, fv1=fv1, W_tension=W_tension, W_combined=W_combined, W_allow=W_allow,
                                               Fnt_prime_at_W=Fnt_prime, capacity_equivalent=V * W_allow, governing=(W_tension <= W_combined ? (u.ePnov < u.ePnt ? "pull-over" : "bolt tension") : "combined shear and tension")))
            push!(bearing_seat_uplift_DC, calculate_demand_to_capacity(V, V * W_allow))
        end
    end
    bearing_seat_chord_connection_demands = [abs.(model.solution.forces[top_chord_elements[2]][1])./1000, abs.(model.solution.forces[top_chord_elements[end-1]][1])./1000]
    demand = ComponentDemands(diagonals=diagonal_demands, top_chord=top_chord_compression_demand, bottom_chord=bottom_chord_tension_demand, top_chord_splice=top_chord_splice_demand, bottom_chord_splice=bottom_chord_splice_demand, bearing_seat_weld=bearing_seat_weld_demands, bearing_seat_compression_field=bearing_seat_compression_field_demands, bearing_seat_chord_connection=bearing_seat_chord_connection_demands, bearing_seat_uplift=bearing_seat_uplift_demands, bearing_seat_uplift_detail=bearing_seat_uplift_detail)


    strength = Strength.Components(diagonal_tensile_strength=diagonal_tensile_strength, diagonal_compressive_strength=diagonal_compressive_strength, chord_compressive_strength=chord_compressive_strength, chord_tensile_strength=chord_tensile_strength, chord_splice_strength=chord_splice_strength, bearing_seat_weld_strength=bearing_seat_weld_strength, bearing_seat_compression_field_strength=bearing_seat_compression_field_strength, bearing_seat_chord_connection_strengths=bearing_seat_chord_connection_strengths, bearing_seat_uplift_strengths=bearing_seat_uplift_strengths, top_chord_connection_strength=top_chord_connection_strengths, bottom_chord_connection_strength=bottom_chord_connection_strengths, eRn_diagonals=eRn_diagonals, eRn_top_chord_connections=eRn_top_chord_connections, eRn_bottom_chord_connections=eRn_bottom_chord_connections, eRn_top_chord=eRn_top_chord, eRn_bottom_chord=eRn_bottom_chord, eRn_chord_splice=eRn_chord_splice, eRn_bearing_seat_weld=eRn_bearing_seat_weld, eRn_bearing_compression_field=eRn_bearing_compression_field, eRn_bearing_seat_chord_connections=eRn_bearing_seat_chord_connections, eRn_bearing_seat_uplift=eRn_bearing_seat_uplift)


    Δ_joist = maximum(abs.([model.solution.displacements[i][2] for i in eachindex(model.solution.displacements)]))

    argmax(abs.([model.solution.displacements[i][2] for i in eachindex(model.solution.displacements)]))

    joist_deflection_DC = calculate_demand_to_capacity(Δ_joist, joist_dimensions.span_length/180)

    # the seat limit states of the support reaction: compression field of the seat webs (gravity) or the seat-to-chord bolts in tension (uplift)
    # (uplift without the seat bolt check: no seat reaction limit state at all)
    seat_reaction_DC = uplift ? (seat_uplift_check ? [bearing_seat_uplift_DC[1].max_DC, bearing_seat_uplift_DC[2].max_DC] : Float64[]) : [bearing_seat_compression_field_DC_1.max_DC, bearing_seat_compression_field_DC_2.max_DC]
    seat_reaction_labels = uplift ? (seat_uplift_check ? ["bearing seat bolts tension end 1", "bearing seat bolts tension end 2"] : String[]) : ["bearing seat compression field end 1", "bearing seat compression field end 2"]

    DC_all = [diagonal_DC.max_DC, top_chord_connection_DC.max_DC, bottom_chord_connection_DC.max_DC, top_chord_compression_DC.max_DC, bottom_chord_tension_DC.max_DC, bottom_chord_splice_DC.max_DC, top_chord_splice_DC.max_DC, bearing_seat_weld_DC_1.max_DC, bearing_seat_weld_DC_2.max_DC, seat_reaction_DC..., bearing_seat_chord_connection_DC_1.max_DC, bearing_seat_chord_connection_DC_2.max_DC, joist_deflection_DC.max_DC]

    DC_labels = ["diagonal", "top chord to diagonal connection", "bottom chord to diagonal connection", uplift ? "top chord tension" : "top chord compression", uplift ? "bottom chord compression" : "bottom chord tension", "bottom chord splice", "top chord splice", "bearing seat weld end 1", "bearing seat weld end 2", seat_reaction_labels..., "bearing seat chord connection end 1", "bearing seat chord connection end 2", "joist deflection"]

    max_DC = maximum(DC_all)

    joist_strength = 1.0/max_DC  #lbs/ft 
    controlling_DC = DC_labels[argmax(DC_all)]

    if controlling_DC == "diagonal"

        failure_location = diagonal_DC.max_location

    elseif controlling_DC == "top chord to diagonal connection"

        failure_location = top_chord_connection_DC.max_location

    elseif controlling_DC == "bottom chord to diagonal connection"

        failure_location = bottom_chord_connection_DC.max_location

    elseif controlling_DC in ("top chord compression", "top chord tension")

        failure_location = top_chord_compression_DC.max_location  

    elseif controlling_DC in ("bottom chord tension", "bottom chord compression")

        failure_location = bottom_chord_tension_DC.max_location 

    elseif controlling_DC == "bottom chord splice"

        failure_location = bottom_chord_splice_DC.max_location 

    elseif controlling_DC == "top chord splice"

        failure_location = top_chord_splice_DC.max_location
        
    else

        failure_location = 0

    end

    limit_state_loads= [(DC_labels[i], 1 ./DC_all[i]) for i in eachindex(DC_labels)]

    demand_to_capacity = DemandToCapacity(diagonals=diagonal_DC, top_chord_connections=top_chord_connection_DC, bottom_chord_connections=bottom_chord_connection_DC, top_chord=top_chord_compression_DC, bottom_chord=bottom_chord_tension_DC, top_chord_splice=top_chord_splice_DC, bottom_chord_splice=bottom_chord_splice_DC, bearing_seat_weld_1=bearing_seat_weld_DC_1, bearing_seat_weld_2=bearing_seat_weld_DC_2, bearing_seat_compression_field_1=bearing_seat_compression_field_DC_1, bearing_seat_compression_field_2=bearing_seat_compression_field_DC_2, bearing_seat_chord_connection_1=bearing_seat_chord_connection_DC_1, bearing_seat_chord_connection_2=bearing_seat_chord_connection_DC_2, joist_deflection=joist_deflection_DC,
        bearing_seat_uplift_1=(isempty(bearing_seat_uplift_DC) ? (DC=NaN, max_location=1, max_DC=NaN) : bearing_seat_uplift_DC[1]), bearing_seat_uplift_2=(isempty(bearing_seat_uplift_DC) ? (DC=NaN, max_location=1, max_DC=NaN) : bearing_seat_uplift_DC[2]),
        all=DC_all, labels=DC_labels, max=max_DC, controlling=controlling_DC, failure_location=failure_location)

    self_weight = calculate_self_weight(model, joist_dimensions.span_length; density = steel_density)

    joist_span = JoistSpan(inputs=inputs, properties=properties, end_types=joist_end_types, model=model, strength=strength, deflection=Δ_joist, demand=demand, demand_to_capacity=demand_to_capacity, limit_state_loads=limit_state_loads, design_load=joist_strength, load_direction=load_direction, self_weight=self_weight)

    return joist_span

end






end #module