function add_to_db_file(dataFileName, x_new, y_new, opt)
    arguments
        dataFileName
        x_new (:, 1)
        y_new (:, 1)
        opt.verbose = false
        opt.warnifdiff = false;
    end

    % Validate that x_new and y_new have the same length
    if length(x_new) ~= length(y_new)
        error('x_new and y_new must have the same length.');
    end
    

    % Check if data file exists
    if exist(dataFileName, 'file')
        % Load existing data
        loadedData = load(dataFileName);
        
        if isfield(loadedData, 'db') && isfield(loadedData.db, 'x') && isfield(loadedData.db, 'y')
    
            x_existing = loadedData.db.x;
            y_existing = loadedData.db.y;
            

            if opt.warnifdiff
                warning_issued = false;
                tol1 = 1e-6;  % Tolerance for x matching (adjust as needed)
                tol2 = 1e-6;  % Tolerance for y matching (adjust as needed)
                
                for i = 1:length(x_new)
                    % Find indices in x_existing that are within tol1 of x_new(i)
                    idx_within_tol = find(abs(x_existing - x_new(i)) <= tol1);
                    
                    for j = 1:length(idx_within_tol)
                        idx_exist = idx_within_tol(j);
                        % If x matches within tolerance, check if y is within tol2
                        if abs(y_existing(idx_exist) - y_new(i)) > tol2
                            warning('x = %.6f (within tol1=%.2e) has conflicting y values: old = %.6f, new = %.6f (difference exceeds tol2=%.2e)', ...
                                x_new(i), tol1, y_existing(idx_exist), y_new(i), tol2);
                            warning_issued = true;
                        end
                    end
                end
                
                if warning_issued
                    fprintf('\nConflicts detected. Please review the data.\n');
                end
            end
            
            % Combine existing and new data
            x_combined = [x_existing; x_new(~ismember(x_new, x_existing))];
            y_combined = [y_existing; y_new(~ismember(x_new, x_existing))];
            
        else
            % File exists but structure is incorrect - initialize new
            warning('mu_eff_data.mat exists but has incorrect structure. Creating new structure.');
            x_combined = x_new;
            y_combined = y_new;
        end
        
    else
        % No existing file - create new data structure
        fprintf('%s not existing. Creating new file.\n', dataFileName);
        x_combined = x_new;
        y_combined = y_new;
    end
    
    % Sort combined data by x (optional but recommended)
    [x_combined, sort_idx] = sort(x_combined);
    y_combined = y_combined(sort_idx);
    
    % Create the structure
    db.x = x_combined;
    db.y = y_combined;
    
    % Save the data structure to file
    save(dataFileName, 'db');


    if opt.verbose
        % Display summary
        fprintf('\n=== Data Summary ===\n');
        fprintf('Total data points: %d\n', length(db.x));
        fprintf('Data range: x = [%.4f, %.4f]\n', min(db.x), max(db.x));
        fprintf('File saved to: %s\n', dataFileName);
    end


end