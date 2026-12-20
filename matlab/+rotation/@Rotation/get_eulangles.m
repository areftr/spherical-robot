function varargout = get_eulangles(R, varargin)
    if isempty(varargin)
    else
        type = char(varargin{1});
    end
    identifier = cell(3,4);
    for i = 1:3     
        switch type(i)
            case 'X'
                identifier{i,1} = 1;
                identifier{i,2} = [1;0;0];
            case 'Y'
                identifier{i} = 2;
                identifier{i,2} = [0;1;0];
            case 'Z'
                identifier{i} = 3;
                identifier{i,2} = [0;0;1];
            otherwise
                error('Wrong Input, in triple sequence among "X","Y" & "Z"');
        end
    end
    identifier{1,3} = find(cross(identifier{2,2},identifier{3,2}));
    identifier{2,3} = find(cross(identifier{3,2},identifier{1,2}));
    identifier{3,3} = find(cross(identifier{1,2},identifier{2,2}));
    identifier{1,4} = nonzeros(cross(identifier{2,2},identifier{3,2}));
    identifier{2,4} = nonzeros(cross(identifier{3,2},identifier{1,2}));
    identifier{3,4} = nonzeros(cross(identifier{1,2},identifier{2,2}));
    
    if isempty(identifier{2,3})
        alpha =  atan2(R(identifier{2,1},identifier{3,1}), R(identifier{3,3},identifier{3,1})*identifier{1,4});
        beta = atan2(sqrt(1-R(identifier{1,1},identifier{3,1})^2), R(identifier{1,1},identifier{3,1}));
        gamma =  atan2(R(identifier{1,1},identifier{2,1}), R(identifier{1,1},identifier{1,3})*identifier{3,4});        
    else
       alpha =  atan2(R(identifier{2,1},identifier{3,1})*identifier{1,4}*-1, R(identifier{3,3},identifier{3,1}));
        beta = atan2(R(identifier{1,1},identifier{3,1})*identifier{2,4}, sqrt(1-R(identifier{1,1},identifier{3,1})^2));
        gamma =  atan2(R(identifier{1,1},identifier{2,1})*identifier{3,4}*-1, R(identifier{1,1},identifier{1,3}));
    end
    
%     disp('1')
%     identifier{2,1},identifier{3,1}
%     disp('/')
%     identifier{3,3},identifier{3,1},identifier{1,4}
%     disp('2')
%     identifier{1,1},identifier{3,1}
%     identifier{1,1},identifier{3,1}, identifier{1,4}
%     disp('3')
%     identifier{1,1},identifier{2,1}
%     identifier{1,1},identifier{1,3},identifier{3,4}
    
    
    if nargin==3
        alpha = rad2deg(alpha);
        beta = rad2deg(beta);
        gamma = rad2deg(gamma);
    end
    if nargout==1 || nargout==0
        varargout{1} = [alpha;beta;gamma];
    elseif nargout==3
        varargout{1} = alpha;
        varargout{2} = beta;
        varargout{3} = gamma;
    else
        error('Wrong Number of Output')
    end                
end