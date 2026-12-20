function var_parsed = parse_data(var_raw)
    if isa(var_raw, "struct")
        fieldName_array = fields(var_raw);
        nFields = length(fieldName_array);
        for iField = 1:nFields
            fieldName = fieldName_array{iField};
            var_parsed.(fieldName) = utils.parse_data(var_raw.(fieldName));
        end
    elseif isa(var_raw, "timeseries")
        var_parsed = parse_leaf(var_raw.Data);
    end
end

function data_parsed = parse_leaf(data_raw)
    if ndims(data_raw) == 3 && ismember(1, size(data_raw))
        data_parsed = squeeze(data_raw)';
    else
        data_parsed = data_raw;
    end
end
