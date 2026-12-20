function simdata_parsed = parse_simout(simdata_raw, groupName_array)
    arguments
        simdata_raw 
        groupName_array (1, :) string
    end
    simdata_parsed = struct();
    fieldName_array = properties(simdata_raw);
    for iField = 1:length(fieldName_array)
        fieldName = string(fieldName_array{iField});
        if ~(isa(simdata_raw.(fieldName), 'struct') || isa(simdata_raw.(fieldName), 'timeseries'))
            continue;
        end        

        subGroupField = fieldName;
        groupName_selected = "gen";
        sec_arr = split(fieldName, "_");
        direct_group = false;
        for iGroupName = 1:length(groupName_array)
            groupName = groupName_array(iGroupName);
            if sec_arr(1).startsWith(groupName)
                rest = extractAfter(sec_arr(1), groupName);
                if strlength(rest) == 0
                    struct_idx = 1;
                else
                    if isnumeric(str2double(rest))
                        struct_idx = str2double(rest);
                    else
                        error("Invalid character after group name")
                    end
                end                
                groupName_selected = groupName;
                if length(sec_arr) > 1
                    subGroupField = join(sec_arr(2:end), "_");
                else
                    direct_group = true;
                end
                break
            end
        end



        if direct_group
            if struct_idx > 1
                simdata_parsed.(groupName_selected)(struct_idx) = ...
                                               utils.parse_data(simdata_raw.(fieldName));
            else
                simdata_parsed.(groupName_selected) = ...
                                               utils.parse_data(simdata_raw.(fieldName));                    
            end
        else
            if length(sec_arr) > 1
                if ismember(sec_arr(1), groupName_array)
                    groupName_selected = sec_arr(1);
                    subGroupField = join(sec_arr(2:end), "_");
                end
            end            
            if struct_idx > 1
                simdata_parsed.(groupName_selected)(struct_idx).(subGroupField) = ...
                                   utils.parse_data(simdata_raw.(fieldName));
            else
                simdata_parsed.(groupName_selected).(subGroupField) = ...
                                   utils.parse_data(simdata_raw.(fieldName));                
            end
        end
    end
end
