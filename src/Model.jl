module Model

using InstaFrame

using ..Properties, ..Geometry 

function run_joist_analysis_model(coordinates, element_connectivity, elements_by_component, element_labels, diagonal_dimensions, diagonal_section_properties, chord_section_properties, diagonal_section_assignments; load_direction::Symbol = :gravity)

    # load_direction = :gravity (1 lb/ft downward on the top chord, qY = -1/12 lb/in.) or :uplift (the same load upward, qY = +1/12)
    load_direction in (:gravity, :uplift) || error("load_direction must be :gravity or :uplift, got $load_direction")
    qY_sign = load_direction == :uplift ? 1.0 : -1.0

    #####define nodes 
    joist_nodes = define_joist_model_nodes(coordinates)

    # element_connectivity, elements_by_component = define_joist_model_element_connectivity(coordinates)

    #define element types 
    elements_by_section, element_sections = Model.define_element_types(elements_by_component, diagonal_section_assignments)

    material = InstaFrame.Material(names=["steel"], E=[29500000.0], ν=[0.3], ρ=[492.0 / 32.17 / 12^4])  ##ρ = lbs * s^2 / in^4

    cross_section = InstaFrame.CrossSection(names=[diagonal_dimensions.name; ["top chord", "bottom chord", "top of girder", "rigid"]], A=[[diagonal_section_properties[i].A for i in eachindex(diagonal_section_properties)]; [chord_section_properties.A, chord_section_properties.A, 10.0E1, 10.0E1]], Iy=[[diagonal_section_properties[i].Iyy for i in eachindex(diagonal_section_properties)]; [chord_section_properties.Iyy, chord_section_properties.Iyy, 10.0E1, 10.0E1]], Iz=[[diagonal_section_properties[i].Ixx for i in eachindex(diagonal_section_properties)]; [chord_section_properties.Ixx, chord_section_properties.Ixx, 10.0E1, 10.0E1]], J=[[diagonal_section_properties[i].A for i in eachindex(diagonal_section_properties)]; [chord_section_properties.J, chord_section_properties.J, 10.0E1, 10.0E1]])

    connection = InstaFrame.Connection(names=["rigid", "pinned"], stiffness=(ux=[Inf, Inf], uy=[Inf, Inf], uz=[Inf, Inf], rx=[Inf, Inf], ry=[Inf, 0.0], rz=[Inf, 0.0]))

    node = InstaFrame.Node(numbers=1:size(joist_nodes, 1), coordinates=joist_nodes)

    element_connections = [fill(("pinned", "pinned"), length(elements_by_section.diagonals)); fill(("rigid","rigid"), size(element_connectivity, 1) - length(elements_by_section.diagonals))]

    #element_connections = [fill(("rigid", "rigid"), length(elements_by_section.diagonals)); fill(("rigid","rigid"), size(element_connectivity, 1) - length(elements_by_section.diagonals))]


    # element = InstaFrame.Element(numbers=1:size(element_connectivity, 1), nodes=element_connectivity, orientation=zeros(Float64, size(element_connectivity, 1)), connections=element_connections, cross_section=element_sections, material=fill("steel", size(element_connectivity, 1)), types=fill("frame", size(element_connectivity, 1)))

    element = InstaFrame.Element(numbers=1:size(element_connectivity, 1), nodes=element_connectivity, orientation=zeros(Float64, size(element_connectivity, 1)), connections=element_connections, cross_section=element_sections, material=fill("steel", size(element_connectivity, 1)), types=element_labels)


    support = InstaFrame.Support(nodes=[node.numbers[end-1], node.numbers[end]], stiffness=(uX=[Inf,0.0], uY=[Inf,Inf], uZ=[Inf,Inf], rX=[Inf,Inf], rY=[Inf,Inf], rZ=[0.0,0.0]))

    # support = InstaFrame.Support(nodes=[54, 67], stiffness=(uX=[Inf,Inf], uY=[Inf,Inf], uZ=[Inf,Inf], rX=[Inf,Inf], rY=[Inf,Inf], rZ=[0.0,0.0]))


    uniform_load = InstaFrame.UniformLoad(labels=[load_direction == :uplift ? "uplift loads" : "gravity loads"], elements=findall(type->type=="top chord", element_sections), magnitudes=(qX=fill(0.0, length(elements_by_component.top_chord)), qY=fill(qY_sign/12, length(elements_by_component.top_chord)), qZ=fill(0.0, length(elements_by_component.top_chord)), mX=fill(0.0, length(elements_by_component.top_chord)), mY=fill(0.0, length(elements_by_component.top_chord)), mZ=fill(0.0, length(elements_by_component.top_chord))))

    point_load = InstaFrame.PointLoad(nothing)

    # analysis_type = "first order"
    model = InstaFrame.solve(node, cross_section, material, connection, element, support, uniform_load, point_load, "first order", [])

    return model

end

function define_joist_model_coordinates(joist, chord_section_properties, bearing_seat, girder, chord)

    #define model coordinates
    
    # #determine joist end node spacing
    # joist_ends = define_joist_ends(joist.span_length, joist.node_spacing)

    #joist diagonals 
    diagonal_coordinates = Geometry.calculate_joist_diagonal_coordinates(joist.span_length, joist.depth, joist.bottom_chord_tail_length, joist.node_spacing, bearing_seat, chord)

    #top chord
    top_chord_coordinates = Geometry.define_top_chord_coordinates(chord_section_properties, diagonal_coordinates, joist)

    #bottom chord
    bottom_chord_coordinates = Geometry.define_bottom_chord_coordinates(joist, chord_section_properties, diagonal_coordinates)

    #top of girder
    top_of_girder_coordinates = Geometry.define_top_of_girder_coordinates(bearing_seat, girder, chord, joist)

    #collect all coordinates 
    coordinates = Geometry.Coordinates(diagonals = diagonal_coordinates, top_chord = top_chord_coordinates, bottom_chord = bottom_chord_coordinates, top_of_girder=top_of_girder_coordinates)

    return coordinates

end

    function define_joist_model_nodes(coordinates)

        joist_coordinates = [(coordinates.diagonals.top[i][1], coordinates.diagonals.top[i][2], 0.0) for i in eachindex(coordinates.diagonals.top)]
    
        joist_coordinates = vcat(joist_coordinates, [(coordinates.diagonals.bottom[i][1], coordinates.diagonals.bottom[i][2], 0.0) for i in eachindex(coordinates.diagonals.bottom)])
    
        joist_coordinates = vcat(joist_coordinates, [(coordinates.top_chord[i][1], coordinates.top_chord[i][2], 0.0) for i in eachindex(coordinates.top_chord)])
    
        joist_coordinates = vcat(joist_coordinates, [(coordinates.bottom_chord[i][1], coordinates.bottom_chord[i][2], 0.0) for i in eachindex(coordinates.bottom_chord)])
    
        joist_coordinates = vcat(joist_coordinates, [(coordinates.top_of_girder[i][1], coordinates.top_of_girder[i][2], 0.0) for i in eachindex(coordinates.top_of_girder)])
    
        joist_nodes = joist_coordinates

        return joist_nodes
    
    end

    function define_joist_model_element_connectivity(coordinates)

        #number of nodes 
        num_top_chord_nodes = size(coordinates.top_chord, 1)
        num_bottom_chord_nodes = size(coordinates.bottom_chord, 1)
        num_top_diagonal_nodes = size(coordinates.diagonals.top, 1)
        num_bottom_diagonal_nodes = size(coordinates.diagonals.bottom, 1)
        num_diagonal_nodes = num_top_diagonal_nodes + num_bottom_diagonal_nodes
        num_top_of_girder_nodes = size(coordinates.top_of_girder, 1)
    
        node_num_offsets = cumsum([num_top_diagonal_nodes, num_bottom_diagonal_nodes, num_top_chord_nodes, num_bottom_chord_nodes, num_top_of_girder_nodes])
    
        #number of elements 
        num_top_chord_elements = num_top_chord_nodes - 1
        num_bottom_chord_elements = num_bottom_chord_nodes - 1
        num_diagonal_elements = size(coordinates.diagonals.bottom, 1)
        # num_top_of_girder_elements = 2
        # elem_num_offsets = cumsum([num_diagonal_elements, num_top_chord_elements, num_bottom_chord_elements, num_top_of_girder_elements]) 
    
        offset = node_num_offsets[1]
        diagonal_elements = [(i, i+offset) for i=1:num_diagonal_elements]
        offset = node_num_offsets[2]
        top_chord_elements = [(i, i+1) .+ offset for i=1:num_top_chord_elements]
        offset = node_num_offsets[3]
        bottom_chord_elements = [(i, i+1) .+ offset for i=1:num_bottom_chord_elements]
    
        offset = node_num_offsets[4]+1
        top_of_girder_elements = [(offset, top_chord_elements[1][2]), (offset+1, top_chord_elements[end][1])]
    
        # top_of_girder_elements = [top_of_girder_elements; (diagonal_elements[1][1], offset); (diagonal_elements[end][1], offset+1)]
    
    
        #rigid links 
    
        #first chord to diagonal link 
        rigid_elements_bearing_seat_1 = [(top_chord_elements[1][2], diagonal_elements[1][1])]

       
    
        #add all typical top chord connections 
        num_typical_top_chord_connections = num_top_chord_nodes - 2 - 2
        diagonal_element_range = [[i, i+1] for i=2:2:num_diagonal_elements-1]
        rigid_elements_top_chord = reduce(vcat, [[(top_chord_elements[i+2][1], diagonal_elements[diagonal_element_range[i][1]][1]), (top_chord_elements[i+2][1], diagonal_elements[diagonal_element_range[i][2]][1])] for i=1:num_typical_top_chord_connections])
    
        #add last top chord to diagonal link
        rigid_elements_bearing_seat_2 = [(top_chord_elements[end][1], diagonal_elements[end][1])]
    
        rigid_elements_top_chord = [rigid_elements_bearing_seat_1; rigid_elements_top_chord; rigid_elements_bearing_seat_2]
    
        #bottom chord
    
        #first two rigid links at bearing seat piece in bottom chord
        rigid_elements_bottom_chord_seat_1 = [(bottom_chord_elements[1][2], diagonal_elements[1][2]), (bottom_chord_elements[1][2], diagonal_elements[2][2])]
    
        # num_typical_bottom_chord_connections = num_top_chord_nodes - 2 - 2
        # diagonal_element_range = [[i, i+1] for i=3:2:num_diagonal_elements-1]
        diagonal_element_range = [[i, i+1] for i=3:2:num_diagonal_elements-1]
        rigid_elements_bottom_chord = [[(bottom_chord_elements[i+2][1], diagonal_elements[diagonal_element_range[i][1]][2]), (bottom_chord_elements[i+2][1], diagonal_elements[diagonal_element_range[i][2]][2])] for i=1:num_typical_top_chord_connections]
    
        rigid_elements_bottom_chord_seat_2 = [(bottom_chord_elements[end][1], diagonal_elements[end-1][2]), (bottom_chord_elements[end][1], diagonal_elements[end][2])]
    
        # rigid_elements_bottom_chord = reduce(vcat, [rigid_elements_bottom_chord_seat_1; rigid_elements_bottom_chord; rigid_elements_bottom_chord_seat_2])
        rigid_elements_bottom_chord = reduce(vcat, [rigid_elements_bottom_chord_seat_1; rigid_elements_bottom_chord])
    
        rigid_elements = [rigid_elements_top_chord; rigid_elements_bottom_chord]
    
        # num_rigid_elements = size(rigid_elements, 1)
    
    
        elements_by_component = (diagonals = diagonal_elements, top_chord=top_chord_elements, bottom_chord = bottom_chord_elements, top_of_girder=top_of_girder_elements, rigid_elements = rigid_elements)

        element_labels = [fill("diagonals", length(diagonal_elements)); fill("top chord", length(top_chord_elements)); fill("bottom chord", length(bottom_chord_elements)); fill("top of girder", length(top_of_girder_elements)); fill("rigid connections", length(rigid_elements))]

        element_connectivity = [diagonal_elements; top_chord_elements; bottom_chord_elements; top_of_girder_elements; rigid_elements]
    
        return element_connectivity, elements_by_component, element_labels
    
    end

    #generic element connectivity builder for non-standard/manually-edited geometry.
    #unlike define_joist_model_element_connectivity (which assumes the fixed
    #"2 diagonals per typical bay" index pattern of the standard, unmodified
    #joist), this builds rigid links by nearest x-position: each diagonal
    #endpoint is rigid-linked to whichever chord node on its side sits closest
    #to it. This works for any diagonal count/spacing, including custom
    #node insertions that break the regular alternating pattern.
    #the top chord's true joist-end tips (its first and last node) are excluded
    #as rigid-link targets, matching the standard geometry's bearing-seat
    #convention where those tips never carry a diagonal connection.
    function define_joist_model_element_connectivity_general(coordinates; support_top_chord_nodes = nothing)

        num_top_diag = length(coordinates.diagonals.top)
        num_bot_diag = length(coordinates.diagonals.bottom)
        num_top_chord = length(coordinates.top_chord)
        num_bot_chord = length(coordinates.bottom_chord)
        num_girder = length(coordinates.top_of_girder)

        node_num_offsets = cumsum([num_top_diag, num_bot_diag, num_top_chord, num_bot_chord, num_girder])

        top_diag_node(i) = i
        bot_diag_node(i) = i + node_num_offsets[1]
        top_chord_node(i) = i + node_num_offsets[2]
        bot_chord_node(i) = i + node_num_offsets[3]
        girder_node(i) = i + node_num_offsets[4]

        #diagonal elements: pair the i-th top endpoint with the i-th bottom endpoint
        diagonal_elements = [(top_diag_node(i), bot_diag_node(i)) for i in 1:num_top_diag]

        #chord elements: consecutive node pairs
        top_chord_elements = [(top_chord_node(i), top_chord_node(i+1)) for i in 1:num_top_chord-1]
        bottom_chord_elements = [(bot_chord_node(i), bot_chord_node(i+1)) for i in 1:num_bot_chord-1]

        #top of girder connects to the 2nd and 2nd-to-last top chord nodes (the real
        #bearing-seat locations), not the true joist-end tips at index 1/end -- unless
        #support_top_chord_nodes explicitly overrides which two top-chord nodes (by
        #local index, left then right) the two supports rigid-link to
        left_support_node, right_support_node = support_top_chord_nodes === nothing ? (2, num_top_chord - 1) : support_top_chord_nodes
        top_of_girder_elements = [(girder_node(1), top_chord_node(left_support_node)), (girder_node(2), top_chord_node(right_support_node))]

        #rigid links: nearest chord node by x-position, on the matching side
        top_chord_x = [p[1] for p in coordinates.top_chord]
        bottom_chord_x = [p[1] for p in coordinates.bottom_chord]

        rigid_elements = Tuple{Int, Int}[]

        top_chord_candidates = 2:(num_top_chord-1)
        for i in 1:num_top_diag
            x = coordinates.diagonals.top[i][1]
            nearest = top_chord_candidates[argmin(abs.(top_chord_x[top_chord_candidates] .- x))]
            push!(rigid_elements, (top_chord_node(nearest), top_diag_node(i)))
        end

        for i in 1:num_bot_diag
            x = coordinates.diagonals.bottom[i][1]
            nearest = argmin(abs.(bottom_chord_x .- x))
            push!(rigid_elements, (bot_chord_node(nearest), bot_diag_node(i)))
        end

        rigid_elements = unique(rigid_elements)

        elements_by_component = (diagonals = diagonal_elements, top_chord=top_chord_elements, bottom_chord = bottom_chord_elements, top_of_girder=top_of_girder_elements, rigid_elements = rigid_elements)

        element_labels = [fill("diagonals", length(diagonal_elements)); fill("top chord", length(top_chord_elements)); fill("bottom chord", length(bottom_chord_elements)); fill("top of girder", length(top_of_girder_elements)); fill("rigid connections", length(rigid_elements))]

        element_connectivity = [diagonal_elements; top_chord_elements; bottom_chord_elements; top_of_girder_elements; rigid_elements]

        return element_connectivity, elements_by_component, element_labels

    end

    function define_element_types(elements_by_component, diagonal_section_assignments)


        diagonal_sections = diagonal_section_assignments
        top_chord_sections = fill("top chord", length(elements_by_component.top_chord))
        bottom_chord_sections = fill("bottom chord", length(elements_by_component.bottom_chord))
        top_of_girder_sections = fill("top of girder", length(elements_by_component.top_of_girder))
        rigid_element_sections = fill("rigid", length(elements_by_component.rigid_elements))
    
        elements_by_section = (diagonals = diagonal_sections, top_chord = top_chord_sections, bottom_chord=bottom_chord_sections, top_of_girder = top_of_girder_sections, rigid_elements = rigid_element_sections)
    
        element_sections = [diagonal_sections; top_chord_sections; bottom_chord_sections; top_of_girder_sections; rigid_element_sections]
    
        return elements_by_section, element_sections
    
    end



end  #module 