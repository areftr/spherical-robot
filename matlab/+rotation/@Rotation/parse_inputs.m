function parse_inputs(obj, var, options)
    disp('s')
    switch options.Method
        case 'euler'
        case 'quat'
        case 'R'
        case 'rodriguez'            
        otherwise
            error('Wrong Method')
    end    
end