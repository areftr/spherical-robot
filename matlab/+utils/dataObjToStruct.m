function structVar = dataObjToStruct(var)
    structVar = 0;
    if isa(var, 'utils.StructHandle')
        fields = properties(var);
    elseif isa(var, 'utils.Data')
        fields = properties(var);
    elseif isa(var, 'struct')
        fields = fieldnames(var);
    else
        return
    end

    if ~isempty(fields)
        structVar = struct();

        for i = 1:length(fields)
            for j = 1:length(var)
                structVar(j).(fields{i}) = 0;
                subval = var(j).(fields{i});
                if isa(subval, 'utils.StructHandle') || ...
                        isa(subval, 'utils.Data') || ...
                        isa(subval, 'struct')
                    structVar(j).(fields{i}) = utils.dataObjToStruct(subval);
                else
                    if ~isempty(subval)
                        if  isenum(subval)
                            structVar(j).(fields{i}) = uint8(subval);
                        elseif isnumeric(subval)
                            structVar(j).(fields{i}) = subval;
                        elseif islogical(subval)
                            structVar(j).(fields{i}) = subval;
                        end
                    end
                end
            end
        end
    end
end