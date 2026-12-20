 function addCubicSurface(obj, surfaceBlockPath,  surface_list, type)
     arguments
         obj 
         surfaceBlockPath 
         surface_list 
         type(1, 1) string {mustBeMember(type, ["baseSurface", "obstacle"])}
     end
    wordConnPath = [surfaceBlockPath, '/', obj.SrfcBlkWordConnName];
    geometryConnPath = [surfaceBlockPath, '/', obj.SrfcBlkGeometryConnName];
    keepBlocks = {surfaceBlockPath, wordConnPath, geometryConnPath};
    allSubBlocks = find_system(surfaceBlockPath, 'SearchDepth', 1, 'Type', 'Block');
    for iKeepBlock = 1:length(keepBlocks)
        if ~ismember(keepBlocks{iKeepBlock}, allSubBlocks)
            error("Required block '" + string(keepBlocks{iKeepBlock}) + "' Does not exists." )
        end
    end
    for i = 1:length(allSubBlocks)
        if ~ismember(allSubBlocks{i}, keepBlocks)
            delete_block(allSubBlocks{i});
        end
    end

    lines = find_system(surfaceBlockPath, 'FindAll', 'on', 'Type', 'line');
    delete_line(lines)

    wordConnPort = get_param(wordConnPath, "PortHandles").RConn;
    shapeConnPort = get_param(geometryConnPath, "PortHandles").RConn;

    wcp_bpos = get_param(wordConnPath, "Position");
    scp_bpos = get_param(shapeConnPort, "Position");
    wcp_pos = utils.bd.get_center(wcp_bpos);
    
    hor_gap = (scp_bpos(1) - wcp_bpos(1))/7;
    ver_gap = 100;

    nSurfaces = numel(surface_list);
    for iSurface = 1:nSurfaces
        surface = surface_list(iSurface);
        switch type
            case "baseSurface"
                rtPath = sprintf('%s/To Base Surface Origin', surfaceBlockPath);
            case "obstacle"
                rtPath = sprintf('%s/To Surface %d Origin', surfaceBlockPath, iSurface);
            otherwise 
                error("Internal Error")
        end
        rt = getSimulinkBlockHandle(rtPath);
        if rt == -1
            rt = add_block('sm_lib/Frames and Transforms/Rigid Transform', ...
                rtPath);
        end
        utils.bd.set_position(rt, "new_ref", wcp_pos + [hor_gap; ver_gap*iSurface], "scale", [1; 1], "centeralize", false);
        set_param(rt, ...
            'TranslationMethod', 'Cartesian', ...
            'TranslationCartesianOffset', mat2str(surface.Centroid));
        set_param(rt, ...
            'RotationMethod', 'RotationMatrix', ...
            'RotationMatrix', mat2str(surface.Orientation));

        rtLConn = get_param(rt, "PortHandles").LConn;
        rtRConn = get_param(rt, "PortHandles").RConn;
        if get_param(rtLConn, "Line") == -1
            add_line(surfaceBlockPath, ...
                wordConnPort, ...
                rtLConn);
        end

        % Add obstacle block
        switch type
            case "baseSurface"
                brPath = sprintf('%s/Base Surface', surfaceBlockPath);
            case "obstacle"
                brPath = sprintf('%s/Cubic Surface %d', surfaceBlockPath, iSurface);
            otherwise 
                error("Internal Error")
        end        
        
        br = getSimulinkBlockHandle(brPath);
        if br == -1
            br = add_block('sm_lib/Body Elements/Brick Solid', brPath);
        end
        utils.bd.set_position(br, "new_ref",wcp_pos + [2*hor_gap; ver_gap*iSurface], "scale", [1; 1], "centeralize", false);
        set_param(br,'BrickDimensions', mat2str(surface.Dim));

        set_param(br, "ExportEntireGeometry", 'on')
        brLConn = get_param(br, "PortHandles").LConn;
        brRConn = get_param(br, "PortHandles").RConn;
        if get_param(brRConn, "Line") == -1
            add_line(surfaceBlockPath, ...
                rtRConn, ...
                brRConn);
        end
        
        % Add spatial contact
        switch type
            case "baseSurface"
                scBlk_path = sprintf('%s/Spatial Contact', surfaceBlockPath);
            case "obstacle"
                scBlk_path = sprintf('%s/Spatial Contact%d', surfaceBlockPath, iSurface);
            otherwise 
                error("Internal Error")
        end         
        
        scBlk = getSimulinkBlockHandle(scBlk_path);
        if scBlk == -1
            scBlk = add_block('sm_lib/Forces and Torques/Spatial Contact Force', ...
                scBlk_path);
        end
        utils.bd.set_position(scBlk, "new_ref",wcp_pos + [3*hor_gap; ver_gap*iSurface], "scale", [1; 5], "centeralize", false);

        cntc_params = surface.contactModel.params;
        set_param(scBlk, 'NormalStiffness', sprintf('%.0e',cntc_params.normal.k))
        set_param(scBlk, 'NormalDamping', sprintf('%.0e',cntc_params.normal.b))
        set_param(scBlk, 'NormalTransitionRegionWidth', sprintf('%.0e',cntc_params.normal.w))
        set_param(scBlk, 'CoefficientOfStaticFriction', sprintf('%.0e',cntc_params.frictional.mu_static))
        set_param(scBlk, 'CoefficientOfDynamicFriction', sprintf('%.0e',cntc_params.frictional.mu_dynamic))
        set_param(scBlk, 'FrictionalCriticalVelocity' , sprintf('%.0e',cntc_params.frictional.v_crit))

        scLConn = get_param(scBlk, "PortHandles").LConn;
        scRConn = get_param(scBlk, "PortHandles").RConn;


        if get_param(scLConn, "Line") == -1
            add_line(surfaceBlockPath, ...
                brLConn, ...
                scLConn);
        end

        if get_param(scRConn, "Line") == -1
            add_line(surfaceBlockPath, ...
                scRConn, ...
                shapeConnPort);
        end
        
        set_param(brPath, "Orientation", "left")

        switch type
            case "baseSurface"
                switch obj.config.env.baseSurfaceContact
                    case "IdealRotation"
                        set_param(scBlk, ...
                            'NormalForceType', 'ProvidedByInput', ...
                            'FrictionType', 'None' ...
                            );                    
                    case "SimscapeContactModel"
                    case "CustomContactModel"
                        set_param(scBlk, ...
                            'NormalForceType', 'ProvidedByInput', ...
                            'FrictionType', 'ProvidedByInput' ...
                            );
                        scBlk_lport = get_param(scBlk, "PortHandles").LConn;

        % Add Simulink-PS Block
        s2pBlk1_path = sprintf('%s/s2p 1', surfaceBlockPath);
        s2pBlk1 = getSimulinkBlockHandle(s2pBlk1_path);
        if s2pBlk1 == -1
            s2pBlk1 = add_block('nesl_utility/Simulink-PS Converter', s2pBlk1_path, 'MakeNameUnique','on');
        end
        set_param(s2pBlk1, "ShowName", 'off')

        utils.bd.set_position(s2pBlk1, "new_ref", utils.bd.get_position(scBlk_lport(2)) - [0.5*hor_gap; 0], "scale", [1; 3], "centeralize",  true);

        s2pBlk1_rconn = get_param(s2pBlk1, "PortHandles").RConn;
        if get_param(scBlk_lport(2), "Line") == -1
            add_line(surfaceBlockPath, ...
                s2pBlk1_rconn, ...
                scBlk_lport(2));
        else
            error("Port is occupied")
        end  
        s2pBlk1_inport = get_param(s2pBlk1, "PortHandles").Inport;

        s2pBlk2_path = sprintf('%s/s2p 2', surfaceBlockPath);
        s2pBlk2 = getSimulinkBlockHandle(s2pBlk2_path);
        if s2pBlk2 == -1
            s2pBlk2 = add_block('nesl_utility/Simulink-PS Converter', s2pBlk2_path, 'MakeNameUnique','on');
        end
        set_param(s2pBlk2, "ShowName", 'off')

        utils.bd.set_position(s2pBlk2, "new_ref", utils.bd.get_position(scBlk_lport(3)) - [0.5*hor_gap; 0], "scale", [1; 3], "centeralize",  true);

        s2pBlk2_rconn = get_param(s2pBlk2, "PortHandles").RConn;
        if get_param(scBlk_lport(3), "Line") == -1
            add_line(surfaceBlockPath, ...
                s2pBlk2_rconn, ...
                scBlk_lport(3));
        else
            error("Port is occupied")
        end  
        s2pBlk2_inport = get_param(s2pBlk2, "PortHandles").Inport;



    fromBlk1_path = sprintf('%s/%s', surfaceBlockPath, "Get Global Fn_cntc");
    fromBlk1 = getSimulinkBlockHandle(fromBlk1_path);
    if fromBlk1 == -1
        fromBlk1 = add_block('simulink/Signal Routing/From', fromBlk1_path, ...
        'MakeNameUnique','on');
    end
    utils.bd.set_position(fromBlk1, ...
        "new_ref", utils.bd.get_position(s2pBlk1_inport) - [0.5*hor_gap + 50*2; 0], ...
        "scale", [3; 0.8], ...
        "centeralize", true);
    set_param(fromBlk1, 'GotoTag', "Fn_cntc")
    fromBlk1_outport = get_param(fromBlk1, "PortHandles").Outport;
    if get_param(s2pBlk1_inport, "Line") == -1
        add_line(surfaceBlockPath, ...
            fromBlk1_outport, ...
            s2pBlk1_inport);
    else
        error("Input is occupied by another line")
    end



    fromBlk2_path = sprintf('%s/%s', surfaceBlockPath, "Global Get Ff_cntc");
    fromBlk2 = getSimulinkBlockHandle(fromBlk2_path);
    if fromBlk2 == -1
        fromBlk2 = add_block('simulink/Signal Routing/From', fromBlk2_path);
    end
    utils.bd.set_position(fromBlk2, ...
        "new_ref", utils.bd.get_position(s2pBlk2_inport) - [0.5*hor_gap + 50*2; 0], ...
        "scale", [3; 0.8], ...
        "centeralize", true);
    set_param(fromBlk2, 'GotoTag', "Ff_cntc")
    fromBlk2_outport = get_param(fromBlk2, "PortHandles").Outport;
    if get_param(s2pBlk2_inport, "Line") == -1
        add_line(surfaceBlockPath, ...
            fromBlk2_outport, ...
            s2pBlk2_inport);
    else
        error("Input is occupied by another line")
    end      



                    otherwise
                        error("Internal Error")
                end

            case "obstacles"
                continue
            otherwise
                error("Internal Error")
        end

       % sensor data for spatial contact
        set_param(scBlk, ...
            'SenseContactSignal', 'on', ...
            'SenseSeparationDistance', 'on', ...
            'SensePenetrationDepth', 'on', ...
            'SenseFrictionalForceMagnitude', 'on', ...
            'SenseNormalForceMagnitude', 'on', ...
            'SenseNormalVelocity', 'on', ...
            'SenseTangentialVelocity', 'on', ...
            "SenseContactBaseRotation", "on", ...
            "SenseContactBaseTranslation", "on", ...
            "SenseContactFollowerRotation", "on", ...
            "SenseContactFollowerTranslation", "on" ...
            );
        scSigNames = {
            'ContactSignal';
            'PenetrationDepth';
            'SeparationDistance';
            'NormalForceMagnitude';
            'FrictionalForceMagnitude';
            'NormalVelocity';
            'TangentialVelocity';
            'Rb';
            'pb';
            'Rf';
            'pf';
            };
        scRConn = get_param(scBlk, "PortHandles").RConn;

        % Add bus creator block
        bcPath = sprintf('%s/Bus Creator %d', surfaceBlockPath, iSurface);
        bc = getSimulinkBlockHandle(bcPath);
        if bc == -1
            bc = add_block('simulink/Signal Routing/Bus Creator', bcPath);
        end
        set_param(bc, "ShowName", 'off')
        set_param(bc, "Inputs", num2str(length(scRConn) - 1))
        bcInport = get_param(bc, "PortHandles").Inport;

        for iPort = 2:length(scRConn)
            scPortH = scRConn(iPort);
            bcPortH = bcInport(iPort - 1);
            sigName = scSigNames{iPort - 1};

            % Add pysical signal to simulink signal block
            p2sPath = sprintf('%s/p2s %d_%d', surfaceBlockPath, iSurface, iPort);
            p2s = getSimulinkBlockHandle(p2sPath);
            if p2s == -1
                p2s = add_block('nesl_utility/PS-Simulink Converter', p2sPath);
            end
            set_param(p2s, "ShowName", "off");
            scPortH_pos = get_param(scPortH, "Position")';
            if iPort == 2
                p2s_first_pos = utils.bd.set_position(p2s,  "new_ref",scPortH_pos + [hor_gap; 0], "scale", [1; 1], "centeralize", true);
            else
                utils.bd.set_position(p2s, "new_ref",scPortH_pos + [hor_gap; 0], "scale", [1; 1], "centeralize", true);
            end
            
            p2sLConn = get_param(p2s, "PortHandles").LConn;

            if get_param(scPortH, "Line") == -1 && get_param(p2sLConn, "Line") == -1
                add_line(surfaceBlockPath, ...
                    scPortH, ...
                    p2sLConn);
            end
            

            p2sOutport = get_param(p2s, "PortHandles").Outport;
            if get_param(p2sOutport, "Line") == -1 && get_param(bcPortH, "Line") == -1
                lineH = add_line(surfaceBlockPath, ...
                    p2sOutport, ...
                    bcPortH);
                set_param(lineH, "Name", sigName);
            end            
        end
        bc_bpos = utils.bd.set_position(bc, "new_ref",p2s_first_pos([1, 2])' + [0; 10] + [1.5*hor_gap; 0], "scale", [1; 3], "centeralize", false);
        

        bcOutport = get_param(bc, "PortHandles").Outport;

        % Add save to workspace block
        swPath = sprintf('%s/Save to Workspace %d', surfaceBlockPath, iSurface);
        sw = getSimulinkBlockHandle(swPath);
        if sw == -1
            sw = add_block('simulink/Sinks/To Workspace', swPath);
        end
        utils.bd.set_position(sw, "new_ref",utils.bd.get_center(bc_bpos) + [0.5*hor_gap; 0], "scale", [1; 1], "centeralize", true);
        
        switch type
            case "baseSurface"
                set_param(sw, "VariableName", sprintf('contactBlock_baseSurface'));
            case "obstacle"
                set_param(sw, "VariableName", sprintf('contactBlock_contact%d', iSurface));
            otherwise 
                error("Internal Error")
        end         
        set_param(sw, "ShowName", 'off')
        swInport = get_param(sw, "PortHandles").Inport;
        if get_param(bcOutport, "Line") == -1 && get_param(swInport, "Line") == -1
            add_line(surfaceBlockPath, ...
                bcOutport, ...
                swInport);
        end  

    end
 end



% function new_bpos = utils.bd.set_position(blk, new_ref, scale, centeralize)
%     old_pos = get_param(blk, "Position");
%     old_width = (old_pos(3) - old_pos(1));
%     old_hight = (old_pos(4) - old_pos(2));
%     new_width = old_width*scale(1);
%     new_hight = old_hight*scale(2);
%     new_bpos = [
%         new_ref(1), new_ref(2), new_ref(1) + new_width, new_ref(2) + new_hight];
%     if centeralize
%         center_shift = [new_width/2; new_hight/2];
%         new_bpos = utils.bd.shift_pos(new_bpos, -center_shift);
%     end
%     set_param(blk, "Position", ...
%         new_bpos);
% end
% 
% function pos = utils.bd.get_center(bpos)
%         pos = [
%             (bpos(3) - bpos(1))/2 + bpos(1);
%         (bpos(4) - bpos(2))/2 + bpos(2)];
% end
% 
% function pos_out = utils.bd.shift_pos(pos, shift)
%     pos_out = [
%         pos(1) + shift(1), ...
%         pos(2) + shift(2), ...
%         pos(3) + shift(1), ...
%         pos(4) + shift(2)];
% end