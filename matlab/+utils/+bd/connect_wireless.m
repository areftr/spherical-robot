function connect_wireless(blk_path, port_send, port_recieve, sigName, opt)
    arguments
        blk_path
        port_send 
        port_recieve 
        sigName char
        opt.hor_gap = 10;
        opt.gototBlk_name = 'Goto'
        opt.fromBlk_name = 'From'
    end
    % Add GOTO
    gotoBlk_path = sprintf('%s/%s', blk_path, opt.gototBlk_name);
    gotoBlk = add_block('simulink/Signal Routing/Goto', gotoBlk_path, ...
        'MakeNameUnique','on');
    set_param(gotoBlk, "ShowName", 'off')
    utils.bd.set_position(gotoBlk, ...
        "new_ref", utils.bd.get_position(port_send) + [0.5*opt.hor_gap + 50*3; 0], ...
        "scale", [3; 0.8], ...
        "centeralize", true);

    gotoBlk_inport = get_param(gotoBlk, "PortHandles").Inport;
    if get_param(gotoBlk_inport, "Line") == -1
        add_line(blk_path, port_send, gotoBlk_inport);
    else
        error("Input is occupied by another line")
    end  
    set_param(gotoBlk, 'GotoTag', sigName)

    % Add From block
    fromBlk_path = sprintf('%s/%s', blk_path, opt.fromBlk_name);
    fromBlk = add_block('simulink/Signal Routing/From', fromBlk_path, ...
        'MakeNameUnique','on');
    set_param(fromBlk, "ShowName", 'off')
    utils.bd.set_position(fromBlk, ...
        "new_ref", utils.bd.get_position(port_recieve) - [0.5*opt.hor_gap + 50*2; 0], ...
        "scale", [3; 0.8], ...
        "centeralize", true);
    set_param(fromBlk, 'GotoTag', sigName)

    fromBlk_outport = get_param(fromBlk, "PortHandles").Outport;
    if get_param(port_recieve, "Line") == -1
        add_line(blk_path, ...
            fromBlk_outport, ...
            port_recieve);
    else
        error("Input is occupied by another line")
    end  
    set_param(gotoBlk, 'GotoTag', sigName)    
end

