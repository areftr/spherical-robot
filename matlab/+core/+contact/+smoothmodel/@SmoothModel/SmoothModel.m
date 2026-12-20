classdef SmoothModel < core.contact.ForceModel    
    methods
        function obj = SmoothModel(opt)
            arguments
                opt.normalStifness {mustBeNonnegative(opt.normalStifness)} = 5e4
                opt.normalDamping {mustBeNonnegative(opt.normalDamping)} = 1e4
                opt.normalTRW {mustBeNonnegative(opt.normalTRW)} = 1e-4
                opt.frictionalStaticCoef {mustBeNonnegative(opt.frictionalStaticCoef)} = 0.5 
                opt.frictionalDynamicCoef {mustBeNonnegative(opt.frictionalDynamicCoef)} = 0.3
                opt.frictionalCriticalVelocity {mustBeNonnegative(opt.frictionalCriticalVelocity)} = 1e-3
            end
            obj.params.normal = struct();
            obj.params.frictional = struct();
            obj.params.normal.k = opt.normalStifness;
            obj.params.normal.b = opt.normalDamping;
            obj.params.normal.w = opt.normalTRW;

            obj.params.frictional.mu_static = opt.frictionalStaticCoef;
            obj.params.frictional.mu_dynamic =  opt.frictionalDynamicCoef;
            obj.params.frictional.v_crit = opt.frictionalCriticalVelocity;
            
            obj.params.frictional.x_lkp = [-3 -1.5 -1 1 1.5 3]*obj.params.frictional.v_crit;
            muk = opt.frictionalDynamicCoef;
            mus = opt.frictionalStaticCoef;
            obj.params.frictional.y_lkp = [-muk -muk -mus mus  muk muk];
            load('data/mu_eff_db_checkpoint.mat', 'db');
            obj.params.mu_eff_db.x = db.x;
            obj.params.mu_eff_db.y = db.y;

        end
        function varargout = smoothing(~, varargin)
            [varargout{1:nargout}] = core.contact.smoothmodel.smoothing(varargin{:});
        end
        function varargout = cal_mu_eff(obj, varargin)
            [varargout{1:nargout}] = core.contact.smoothmodel.cal_mu_eff(varargin{:}, obj.params);
        end
        function varargout = cal_force(obj, varargin)
            [varargout{1:nargout}] = core.contact.smoothmodel.cal_force(varargin{:}, obj.params);
        end        
    end
end



