function addHandles(obj)
    nSenOutputs = 6;
    outputSigName_array = {
        'theta_hjnt'; 
        'omega_hjnt'; 
        'alpha_hjnt'; 
        'r_cHndl'; 
        'v_cHndl'; 
        'a_cHndl';       
        };
    outputAddress_array = {
        'dof.kin.pos';
        'dof.kin.vel';
        'dof.kin.acc';
        'com.lin.pos';
        'com.lin.vel';
        'com.lin.acc';    
        };
    params = obj.params;

    handlesBlockPath = obj.bd_.handles;
    SphrConnBlk_Path = [handlesBlockPath,'/', obj.HandlesBlockSphreConn];
    senOutBlk_Path = [handlesBlockPath, '/', obj.HandlesBlockSenOut];
    cmdInBlk_Path = [handlesBlockPath, '/', obj.HandlesBlockCmdIn];
    keepBlocks = {SphrConnBlk_Path, senOutBlk_Path, cmdInBlk_Path};

    utils.bd.clear_subsystem(handlesBlockPath, keepBlocks)    

    SphrConnBlk_port = get_param(SphrConnBlk_Path, "PortHandles").RConn;
    senOutBlk_port = get_param(senOutBlk_Path, "PortHandles").Inport;
    cmdInBlk_port = get_param(cmdInBlk_Path, "PortHandles").Outport;


    refpos_left = utils.bd.get_position(SphrConnBlk_port);
    refpos_right = utils.bd.get_position(senOutBlk_port);

    hor_gap = (refpos_right(1) - refpos_left(1))/6;
    ver_gap = 400;
    
    nHndl = length(params.robot.hndl);

    % Add Mus
    demuxBlk_path = sprintf('%s/demux', handlesBlockPath);
    demuxBlk = getSimulinkBlockHandle(demuxBlk_path);
    if demuxBlk == -1
        demuxBlk = add_block('simulink/Signal Routing/Demux', demuxBlk_path);
    end
    set_param(demuxBlk, "Outputs", num2str(nHndl))
    set_param(demuxBlk, "ShowName", 'off')
    utils.bd.set_position(demuxBlk, ...
        "new_ref", utils.bd.get_position(cmdInBlk_port) + [hor_gap; 0], ...
        "scale", [1; 3], ...
        "centeralize",  true);

    demuxBlk_inport = get_param(demuxBlk, "PortHandles").Inport;
    if get_param(demuxBlk_inport, "Line") == -1
        add_line(handlesBlockPath, ...
            cmdInBlk_port, ...
            demuxBlk_inport);
    end 
    demuxBlk_outport = get_param(demuxBlk, "PortHandles").Outport;
    


    for iHndl = 1:nHndl

        %% Create Handle Subsystem
        hBlk_path = sprintf('%s/Handle %d',handlesBlockPath,iHndl);
        hBlk = add_block('SphrRobot_lib/Handle',hBlk_path);
        utils.bd.set_position(hBlk, "new_ref", refpos_left +[hor_gap; ver_gap*(iHndl - 1)], "scale", [2;2], "centeralize", false);
        set_param(hBlk, 'mass', sprintf('params.robot.hndl(%d).mass', iHndl))
        set_param(hBlk, 'dim', sprintf('params.robot.hndl(%d).dim', iHndl))
        set_param(hBlk, 'r_c_rel_o', sprintf('params.robot.hndl(%d).r_c_rel_o', iHndl))
        set_param(hBlk, 'I_c_prnc', sprintf('params.robot.hndl(%d).I_c_prnc', iHndl))
        set_param(hBlk, 'I_c_prdc', sprintf('params.robot.hndl(%d).I_c_prdc', iHndl))
        set_param(hBlk, 'I_c', sprintf('params.robot.hndl(%d).I_c', iHndl))
        set_param(hBlk, 'I_o', sprintf('params.robot.hndl(%d).I_o', iHndl))
        set_param(hBlk, 'k', sprintf('params.robot.hndl(%d).k', iHndl))
        set_param(hBlk, 'c', sprintf('params.robot.hndl(%d).c', iHndl))
        set_param(hBlk, 'r_o_rel_oPrnt_fPrnt', sprintf('params.robot.hndl(%d).r_o_rel_oPrnt_fPrnt', iHndl))
        set_param(hBlk, 'R_base_rel_prnt', sprintf('params.robot.hndl(%d).R_base_rel_prnt', iHndl))
        set_param(hBlk, 'theta0_hjnt', sprintf('params.sim.init.hjnt(%d).pos', iHndl))
        set_param(hBlk, 'omega0_hjnt', sprintf('params.sim.init.hjnt(%d).vel', iHndl))

        % hBlk_lconnport = get_param(hBlk, "PortHandles").LConn;
        % if get_param(hBlk_lconnport, "Line") == -1
        %     add_line(handlesBlockPath, ...
        %         SphrConnBlk_port, ...
        %         hBlk_lconnport);
        % end
        hBlk_inport = get_param(hBlk, "PortHandles").Inport;

        utils.bd.connect_wireless(handlesBlockPath, ...
            demuxBlk_outport(iHndl), hBlk_inport, ...
            sprintf("tau%d", iHndl));
        hBlk_outport = get_param(hBlk, "PortHandles").Outport;

        % Add Save to workspace
        swBlk_path = sprintf('%s/Save to Workspace %d', handlesBlockPath, iHndl);
        swBlk = getSimulinkBlockHandle(swBlk_path);
        if swBlk == -1
            swBlk = add_block('simulink/Sinks/To Workspace', swBlk_path);
        end
        set_param(swBlk, "ShowName", 'off')
        set_param(swBlk, 'VariableName', sprintf('hndl%d', iHndl))
        utils.bd.set_position(swBlk, ...
            "new_ref", utils.bd.get_position(hBlk_outport) + [0.5*hor_gap; 50*nSenOutputs/2], "scale", [1; 1], "centeralize",  true);

        swBlk_inport = get_param(swBlk, "PortHandles").Inport;
        if get_param(swBlk_inport, "Line") == -1
            add_line(handlesBlockPath, ...
                hBlk_outport, ...
                swBlk_inport);
        end  

        % Add bus Selector block
        bsBlk_path = sprintf('%s/Bus Selector %d', handlesBlockPath, iHndl);
        bsBlk = getSimulinkBlockHandle(bsBlk_path);
        if bsBlk == -1
            bsBlk = add_block('simulink/Signal Routing/Bus Selector', bsBlk_path);
        end
        set_param(bsBlk, "ShowName", 'off')
        utils.bd.set_position(bsBlk, "new_ref", utils.bd.get_position(hBlk_outport) + [0.5*hor_gap; 0], "scale", [1; nSenOutputs], "centeralize",  true);

        bs_inport = get_param(bsBlk, "PortHandles").Inport;
        if get_param(bs_inport, "Line") == -1
            add_line(handlesBlockPath, ...
                hBlk_outport, ...
                bs_inport);
        end  
        set_param(bsBlk, 'OutputSignals', strjoin(outputAddress_array, ','));

        bs_outport = get_param(bsBlk, "PortHandles").Outport;
        for iSenOutput = 1:nSenOutputs
            % Add GOTO
            gotoBlk_path = sprintf('%s/Send %s%d', handlesBlockPath,  outputSigName_array{iSenOutput}, iHndl);
            gotoBlk = getSimulinkBlockHandle(gotoBlk_path);
            if gotoBlk == -1
                gotoBlk = add_block('simulink/Signal Routing/Goto', gotoBlk_path);
            end
            set_param(gotoBlk, "ShowName", 'off')
            utils.bd.set_position(gotoBlk, "new_ref", utils.bd.get_position(bs_outport(iSenOutput)) + [0.5*hor_gap; 0], "scale", [3; 0.8], "centeralize", true);
    
            gotoBlk_inport = get_param(gotoBlk, "PortHandles").Inport;
            if get_param(bs_outport(iSenOutput), "Line") == -1 && get_param(gotoBlk_inport, "Line") == -1
                add_line(handlesBlockPath, ...
                    bs_outport(iSenOutput), ...
                    gotoBlk_inport);
            end  
            set_param(gotoBlk, 'GotoTag', sprintf('%s%d', outputSigName_array{iSenOutput}, iHndl))
        end
    end
    % Assemble
    for iHndl = 1:nHndl
        hBlk = get_param(sprintf('%s/Handle %d',handlesBlockPath,iHndl), 'Handle');
        hBlk_lconnport = get_param(hBlk, "PortHandles").LConn;

        if params.robot.hndl(iHndl).parent == 0
            prnt_rport = SphrConnBlk_port;
        else
            prntHndlBlk = get_param(sprintf('%s/Handle %d',handlesBlockPath,params.robot.hndl(iHndl).parent), 'Handle');
            prnt_rport = get_param(prntHndlBlk, "PortHandles").RConn;
        end
        if get_param(hBlk_lconnport, "Line") == -1
            add_line(handlesBlockPath, ...
                prnt_rport(1), ...
                hBlk_lconnport);
        else
            error("Input port is occupied")
        end
    end

    % Add bus Creator block
    bcBlk_path = sprintf('%s/Bus Creator', handlesBlockPath);
    bcBlk = getSimulinkBlockHandle(bcBlk_path);
    if bcBlk == -1
        bcBlk = add_block('simulink/Signal Routing/Bus Creator', bcBlk_path);
    end
    set_param(bcBlk, "ShowName", 'off')
    set_param(bcBlk, "Inputs", sprintf('%d', nSenOutputs))

    utils.bd.set_position(bcBlk, "new_ref", refpos_right -  [0.5*hor_gap; 0], "scale", [1; nSenOutputs*nHndl], "centeralize",  true);

    
    bcBlk_outport = get_param(bcBlk, "PortHandles").Outport;
    if get_param(bcBlk_outport, "Line") == -1 && get_param(senOutBlk_port, "Line") == -1
        add_line(handlesBlockPath, ...
            bcBlk_outport, ...
            senOutBlk_port);
    end  

    bcBlk_inport = get_param(bcBlk, "PortHandles").Inport;
    for iSenOutput = 1:nSenOutputs
        % Add Mux
        muxBlk_path = sprintf('%s/mux %d', handlesBlockPath, iSenOutput);
        muxBlk = getSimulinkBlockHandle(muxBlk_path);
        if muxBlk == -1
            muxBlk = add_block('simulink/Signal Routing/Mux', muxBlk_path);
        end
        set_param(muxBlk, "Inputs", num2str(nHndl))
        set_param(muxBlk, "ShowName", 'off')

        utils.bd.set_position(muxBlk, "new_ref", utils.bd.get_position(bcBlk_inport(iSenOutput)) - [0.5*hor_gap; 0], "scale", [1; 2], "centeralize",  true);

        muxBlk_outport = get_param(muxBlk, "PortHandles").Outport;
        if get_param(bcBlk_inport(iSenOutput), "Line") == -1
            lineH = add_line(handlesBlockPath, ...
                muxBlk_outport, ...
                bcBlk_inport(iSenOutput));
            set_param(lineH, "Name",  sprintf('%s', outputSigName_array{iSenOutput}));
        end  

        muxBlk_inport = get_param(muxBlk, "PortHandles").Inport;

        for iHndl = 1:nHndl
            % Add From block
            fromBlk_path = sprintf('%s/Recieve %d%s', handlesBlockPath, iHndl,  outputSigName_array{iSenOutput});
            fromBlk = getSimulinkBlockHandle(fromBlk_path);
            if fromBlk == -1
                fromBlk = add_block('simulink/Signal Routing/From', fromBlk_path);
            end
            set_param(fromBlk, "ShowName", 'off')
            utils.bd.set_position(fromBlk, "new_ref", utils.bd.get_position(muxBlk_inport(iHndl)) - [0.5*hor_gap; 0], "scale", [3; 1], "centeralize", true);
            set_param(fromBlk, 'GotoTag', sprintf('%s%d', outputSigName_array{iSenOutput}, iHndl))

            fromBlk_outport = get_param(fromBlk, "PortHandles").Outport;
            if get_param(fromBlk_outport, "Line") == -1 && get_param(muxBlk_inport(iHndl), "Line") == -1
                add_line(handlesBlockPath, ...
                    fromBlk_outport, ...
                    muxBlk_inport(iHndl));
            end  
            set_param(gotoBlk, 'GotoTag', sprintf('%s%d', outputSigName_array{iSenOutput}, iHndl))
        end
    end
end



