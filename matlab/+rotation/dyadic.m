function output = dyadic(vec1, vec2)
    output = repmat(vec1, [1 3])*0;
    for i = 1:3
        for j = 1:3
            output(i, j) = vec1(i)*vec2(j);
        end
    end
    
end