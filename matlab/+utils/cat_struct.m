function [T, var_struct_cut] = cat_struct(var_struct, n, N)
    fieldName_array = fields(var_struct);
    nFields = length(fieldName_array);
    for iField = 1:nFields
        fieldName = fieldName_array{iField};
        val = var_struct.(fieldName);
        if(ismatrix(val) && size(val, 1) == N)
            var_struct_cut.(fieldName) = val(1:n, :);
        elseif (ndims(val) == 3 && size(val, 3) == N)
            continue
        else
            fprintf("Warning: invalid data dimnesions\n");
        end
    end
    if(exist("var_struct_cut", "var"))
        T = struct2table(var_struct_cut);
    else
        T = [];
    end
end