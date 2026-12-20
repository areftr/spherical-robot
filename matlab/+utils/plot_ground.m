function plot_ground(dim_x, dim_y)
    arguments
        dim_x = [-2 2]
        dim_y = [-2 2]
    end
    if dim_x(2) <= dim_x(1)
        error('Invalid x dimension to ground')
    end
    if dim_y(2) <= dim_y(1)
        error('Invalid y dimension to ground')
    end    
    [x,y] = meshgrid(dim_x(1):0.2:dim_x(2),dim_y(1):0.2:dim_y(2));
    z = zeros(size(x));
    surf(x,y,z,'FaceAlpha',0.2,'EdgeColor',[0.7 0.7 0.7])
end