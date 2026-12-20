function s = assign_bool_fields(value,s)
    arguments
        value (1, 1) logical
        s struct
    end
    fieldName_array = fieldnames(s);
    for iField = 1:length(fieldName_array)
        if isa(s.(fieldName_array{iField}), 'struct')
            s.(fieldName_array{iField}) = utils.assign_bool_fields(value,s.(fieldName_array{iField}));
        else
            s.(fieldName_array{iField}) = value;
        end
    end
end

