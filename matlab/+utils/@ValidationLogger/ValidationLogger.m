classdef ValidationLogger < handle

    properties (SetAccess=private)
        N
        n
        ref_arr
        test_arr
        err_arr
        errn_arr
        tol
        is_ref_stored
        is_test_stored
        is_err_stored
        is_initiated = false
    end
    properties (SetAccess=private)
        latest_ref
        latest_test
        latest_err
        latest_errn
        is_valid_
    end
    
    properties (Dependent)

    end
    properties (Access=private, Hidden)
        namestr_
    end
    
    properties
        name
        target
        targetInfo
        timespan
    end
    
    methods
        function obj = ValidationLogger(N, n, opt)
            arguments
                N (1, 1)  {mustBeInteger, mustBePositive}
                n (1, 1)  {mustBeInteger, mustBePositive}
                opt.tol {mustBePositive} = 1e-6
                opt.name (1, 1)  string = ""
                opt.timespan = []
                opt.target (1, 1) string = ""
                opt.targetInfo (1, 1) string = ""
                opt.is_ref_stored (1, 1) logical = false
                opt.is_test_stored (1, 1) logical = false
                opt.is_data_stored (1, 1) logical = false
                opt.is_err_stored (1, 1) logical = false
                
            end
            obj.N = N;
            obj.n = n;
            obj.tol = opt.tol;
            obj.name = opt.name;
            if strcmp(obj.name, "")
                obj.namestr_ = ".";
            else
                obj.namestr_ = " for " + obj.name + ".";
            end
            
            obj.target = opt.target;
            obj.targetInfo = opt.targetInfo; 
            if opt.is_data_stored
                opt.is_ref_stored = true;
                opt.is_test_stored = true;
            end

            obj.is_ref_stored = opt.is_ref_stored;
            obj.is_test_stored = opt.is_test_stored;
            obj.is_err_stored = opt.is_err_stored;


            obj.reset();
            obj.timespan = opt.timespan;
        end
        

        function value = is_valid(obj)
            if ~obj.is_initiated
                warning("Validation is not evaluated")
                value = false;
            else
                value = obj.is_valid_;
            end
            
        end

        function value = get.ref_arr(obj)
            if obj.is_ref_stored
                value = obj.ref_arr;
            else
                error("Reference value is not stored" + obj.namestr_)
            end
        end

        function value = get.test_arr(obj)
            if obj.is_test_stored
                value = obj.test_arr;
            else
                error("Test value is not stored" + obj.namestr_)
            end
        end

        function value = get.err_arr(obj)
            if obj.is_err_stored
                value = obj.err_arr;
            else
                error("Error is not stored" + obj.namestr_)
            end
        end
        
        function update_data(obj, ref, test, iStep, time)
            arguments
                obj 
                ref {mustHaveValidSize(ref, obj)}
                test {mustHaveValidSize(test, obj)}
                iStep (1, 1)  {mustBeInteger, mustBePositive}
                time = []
            end
            if obj.is_ref_stored
                obj.ref_arr(iStep, :) = ref;
            end
            if obj.is_test_stored
                obj.test_arr(iStep, :) = test;
            end
            obj.latest_ref = ref;
            obj.latest_test = test;
            obj.update_err(test - ref, iStep, time);

        end

        function reset(obj)
            obj.is_initiated = false;
            obj.is_valid_ = true;
            if obj.is_ref_stored
                obj.ref_arr = zeros(obj.N, obj.n);
            else
                 obj.ref_arr = [];
            end
            if obj.is_test_stored
                obj.test_arr = zeros(obj.N, obj.n);
            else
                obj.test_arr = [];
            end
            
            if obj.is_err_stored
                obj.err_arr = zeros(obj.N, obj.n);
            else
                obj.err_arr = [];
            end

            obj.errn_arr = zeros(obj.N, 1);

            obj.timespan = [];
        end

        function update_err(obj, err, iStep, time)
            arguments
                obj 
                err {mustHaveValidSize(err, obj)}
                iStep 
                time = [] 
            end
            obj.is_initiated = true;
            if isempty(time)
                if ~isempty(obj.timespan)
                    time = obj.timespan(iStep);
                end
            end
            if norm(err) > obj.tol
                if isempty(obj.targetInfo)
                    finstr = ")\n";
                else
                    finstr = ")[" + obj.targetInfo + "]\n";
                end
                if obj.is_valid_ || iStep == 1
                    % if time
                        fprintf("(i=" + num2str(iStep) + ",t="+ num2str(time, 4) + ")" + ": Invalid error" + obj.namestr_ + "(" + num2str(norm(err), 4)+finstr);
                    % else
                    %     fprintf("(" + num2str(iStep) + ")" + ": Invalid error" + obj.namestr_ + "\n");
                    % end
                    obj.is_valid_ = false;
                end
            end
            obj.latest_err = err;
            obj.errn_arr(iStep) = norm(err);
            obj.latest_errn = norm(err);
            if obj.is_err_stored
                obj.err_arr(iStep, :) = err;
            end
            
        end

        function data = show(obj)
            disp(obj.latest_errn)
            data = [obj.latest_ref, obj.latest_test, obj.latest_err];
        end
    end
end


function mustHaveValidSize(x, obj)
    if ~isequal(size(x), [obj.n, 1])
        error("Input must be of size [%d %d].", obj.n, 1);
    end
end

