function [fig, comp] = plot_dims(timespan_arr, data_arr, opt)
    arguments
        timespan_arr (1, :) cell
        data_arr (1, :) cell
        opt.fig = []
        opt.figname (1, 1) string = ""
        opt.varname (1, 1) string = "Untitled Data"
        opt.symbol (1, 1) string = ""
        opt.unit (1, 1) string = ""
        opt.unitconv = 1
        opt.lables (1, :) string = strings(1, 0)
        opt.legplots (3, 1)  = [false; false; true]
        opt.ignoremask (3, :) logical = zeros(3, 0, 'logical')
        opt.xlabel (1, 1) string = "Time (s)"
    end
    


    if isempty(opt.symbol)
        symbolstr = "";
    else
        symbolstr = "{" + opt.symbol + "}  ";
    end

    if isempty(opt.unit)
        unitstr = "";
    else
        unitstr = " (" + opt.unit + ")";
    end  
    fig = opt.fig;
    if isempty(fig)
        fig = figure("NumberTitle", "off");
    else
        if ~isa(fig, 'matlab.ui.Figure')
            error("wrong object passed as figure")
        end
    end
    if ~isempty(opt.figname)
        fig.Name = opt.figname;
    end

    % Parse Data
    if isa(data_arr, "cell")
        if size(data_arr, 1) ~= 1
            error("Invalid cell data size")
        end
    else
        data_arr = {data_arr};
    end
    nData = length(data_arr);
    for iData = 1:nData
        data = data_arr{iData};
        if size(data, 2)~=3
            error("Each data should have dimension of 3")
        end
    end

    if isa(timespan_arr, "cell")
        if any(size(timespan_arr) ~= [1, nData])
            error("Invalid cell data size")
        end
    else
        timespan_base = timespan_arr;
        timespan_arr = cell(1, nData);
        for iData = 1:nData
            timespan_arr{1, iData} = timespan_base;
        end
    end

    % Parse Labels
    if isempty(opt.lables)
        opt.legplots = zeros(3, 1, 'logical');
    else
        if length(opt.lables) ~= nData
            error("Legend array size mistmacth with data array")
        end
    end
    
    if isempty(opt.ignoremask)
        opt.ignoremask = zeros(3, nData, 'logical');
    else
        if size(opt.ignoremask, 2)~= nData
            error("Wrong dimension for ignore mask")
        end
    end
    subp = cell(3, 1);

    %% Plot

    ylabelsup = [
        "x";
        "y";
        "z"
        ];

    for iPlot = 1:3
        subp{iPlot} = subplot(3, 1, iPlot);
        hold on, grid on, box on
        if iPlot == 1
            title(opt.varname)
        end

        applied_indices = zeros(1, nData, 'logical');
        for iData = 1:nData
            if opt.ignoremask(iPlot, iData)
                continue
            end
            timespan = timespan_arr{1, iData};
            data = data_arr{1, iData};

            if size(timespan, 1) ~= size(data, 1)
                error("Incompatible size for timespand and data number + " + iData)
            end
            if iData == 1 
                plot(timespan, data(:, iPlot)*opt.unitconv, ...
                    "LineWidth", 1.5)
            elseif iData == nData
                plot(timespan, data(:, iPlot)*opt.unitconv, ...
                    "LineWidth", 1.5, 'LineStyle', ':')
            else
                plot(timespan, data(:, iPlot)*opt.unitconv, ...
                    "LineWidth", 1.5, 'LineStyle', '-.')
            end
            applied_indices(1, iData) = true;
        end
        if opt.legplots(iPlot)
               legend(opt.lables(1, applied_indices))
        end
        ylim padded
        xlim tight
        str = symbolstr + ylabelsup(iPlot) + unitstr;
        ylabel(str)
        
    end
    xlabel(opt.xlabel)

    comp.subplots = subp;
    comp.fig = fig;
end