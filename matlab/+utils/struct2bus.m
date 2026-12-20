function busObj = struct2bus(structVar, busName)
    if nargin < 2
        busName = inputname(1);
        if isempty(busName)
            busName = 'BusObj';
        end
    end

    fields = fieldnames(structVar);
    elems = [];

    for i = 1:numel(fields)
        f = fields{i};
        val = structVar.(f);

        elem = Simulink.BusElement;
        elem.Name = f;

        if isstruct(val)
            % Recursively create a nested bus
            nestedBusName = [busName '_' f];
            nestedBus = struct2bus(val, nestedBusName);

            % Attach nested bus type
            elem.DataType = ['Bus: ' nestedBusName];

            % Assign bus to base workspace
            assignin('base', nestedBusName, nestedBus);
        else
            % Leaf element → determine datatype
            elem.DataType = class(val);
            elem.Dimensions = size(val);
        end

        elems = [elems; elem];
    end

    % Create the bus object
    busObj = Simulink.Bus;
    busObj.Elements = elems;

    % Assign to base workspace so Simulink can see it
    assignin('base', busName, busObj);
end