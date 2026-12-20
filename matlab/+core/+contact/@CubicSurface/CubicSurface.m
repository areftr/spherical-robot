classdef CubicSurface < core.contact.Surface
    properties
        Centroid
        Dim
        Orientation
    end
    
    methods
        function obj = CubicSurface(centroid, dim, orientation)
            arguments
                centroid
                dim (3, 1) = [0.5; 0.5; 0.5]
                orientation (3, 3) = eye(3)
            end
            if length(centroid) == 2
                obj.Centroid = [centroid(1); centroid(2); dim(3)/2];
            elseif length(centroid) == 3
                obj.Centroid = [
                    centroid(1);
                    centroid(2); 
                    centroid(3)];
            else
                error("centriod must be a vector of length 2 or 3")
            end
            obj.Dim = dim;
            obj.Orientation = orientation;
            obj.contactModel = core.contact.smoothmodel.SmoothModel();
        end

    end
end