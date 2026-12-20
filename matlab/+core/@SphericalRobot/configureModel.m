function configureModel(obj)
    if ~bdIsLoaded(obj.opt.simulinkModelName)
        try 
            load_system(obj.opt.simulinkModelName);
        catch
            error("Model '" + opt.simulinkModelName + "' Not found")
        end
    end

    obj.simulinkModelName = obj.opt.simulinkModelName;          
    obj.bd_.physicalModel = [obj.simulinkModelName, '/', obj.opt.plantBlockRelPath];
    obj.bd_.field = [obj.bd_.physicalModel, '/', obj.FieldBlockName];
    obj.bd_.baseSurface = [obj.bd_.field, '/', obj.BaseGroundBlockName];
    obj.bd_.obstacles = [obj.bd_.field, '/', obj.ObstaclesBlockName];
    obj.bd_.handles = [obj.bd_.physicalModel, '/', obj.HandlesBlockName];
    
    requiredBlocks = fieldnames(obj.bd_);
    for iReqBlock = 1:length(requiredBlocks)
        reqBlock = requiredBlocks{iReqBlock};
        if isempty(find_system(obj.bd_.(reqBlock), 'SearchDepth', 0))
                error("Required block '" + string(reqBlock) + "' does not exists")
        end
    end
   if obj.config.env.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation
       switch obj.config.env.baseSurface
           case core.contact.enums.SurfaceType.FlatLevel
               obj.config.model.translationConstraint = obj.ConstrainedTranslationType;
            otherwise
                error("Undefined Or Unimplemented")
       end
   else
       obj.config.model.translationConstraint = 0;
   end
   model_storage_path = fullfile(obj.workspace, 'data', obj.ModelStorageFileName);
   if exist(model_storage_path, 'file') && ~obj.opt.reconfModel
    data = load(model_storage_path, 'baseSurfaceConfig', 'hndl', 'baseSurface', 'obstacle');
   else
       data.baseSurfaceConfig = 0;
       data.baseSurface = 0;      
       data.obstacle = 0;
       data.hndl = 0;
   end

   update_modelStorage = false;

   if ~isequal(obj.params.robot.hndl, data.hndl) || obj.opt.reconfModel
        update_modelStorage = true;
        obj.addHandles();   
        data.hndl = obj.params.robot.hndl;
   end


   if ~isequal(obj.params.env.baseSurface, data.baseSurface) || ...
            ~isequal(obj.config.env, data.baseSurfaceConfig) || ...
            obj.opt.reconfModel
        update_modelStorage = true;      
        obj.addCubicSurface(obj.bd_.baseSurface, obj.params.env.baseSurface, "baseSurface");
        data.baseSurfaceConfig = obj.config.env;
        data.baseSurface = obj.params.env.baseSurface;
   end   

   if ~isequal(obj.params.env.obstacle, data.obstacle) || obj.opt.reconfModel
        update_modelStorage = true;
        obj.addCubicSurface(obj.bd_.obstacles, obj.params.env.obstacle, "obstacle");   
        data.obstacle = obj.params.env.obstacle;
   end

   if update_modelStorage
    save(model_storage_path, '-struct', 'data');
    save_system(obj.simulinkModelName);
   end
   obj.is_simscape_prepared = true;
end