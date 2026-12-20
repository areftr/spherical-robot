classdef StructHandle < handle & dynamicprops
    properties
    end
    methods
        function obj = StructHandle(propName_list, opt)
            arguments
                propName_list (1, :) string = []
                opt.Name (1, 1) string = ""
            end
            obj.addprops(propName_list);
        end

        function addprops(obj, propName_list)
            arguments
                obj 
                propName_list (1, :) string
            end
            existingPropName_list = properties(obj);
            for iPropName = 1:numel(propName_list)
                propName = propName_list(iPropName);
                if ismember(propName, existingPropName_list)
                    error("Property '" + string(propName) + "' already exists.")
                end
                obj.addprop(propName);
                obj.(propName) = [];
            end            
        end
    end
end