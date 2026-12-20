function clear_subsystem(subsysPath, keepBlocks)
    arguments
        subsysPath 
        keepBlocks (1, :) cell = {}
    end
    keepBlocks = [{subsysPath}, keepBlocks];
    allSubBlocks = find_system(subsysPath,'SearchDepth', 1, 'Type', 'Block');
    for iKeepBlock = 1:length(keepBlocks)
        if ~ismember(keepBlocks{iKeepBlock}, allSubBlocks)
            error("Required block '" + string(keepBlocks{iKeepBlock}) + "' Does not exists." )
        end
    end

    for i = 1:length(allSubBlocks)
        h = get_param(allSubBlocks{i}, 'Handle');
        if ~ismember(allSubBlocks{i}, keepBlocks) && ishandle(h)
            delete_block(allSubBlocks{i});
        end
    end
    delete_line(find_system(subsysPath,'FindAll','on','Type','line'));    
end