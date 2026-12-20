function output = get_vctr(str)
    output = zeros(3, 1, 'sym');
    output(1, 1) = sym(str + "_x", 'real');
    output(2, 1) = sym(str + "_y", 'real');
    output(3, 1) = sym(str + "_z", 'real');
end
