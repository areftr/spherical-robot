function output = get_prdc(str)
    output = zeros(3, 1, 'sym');
    output(1, 1) = sym(str + "_yz", 'real');
    output(2, 1) = sym(str + "_zx", 'real');
    output(3, 1) = sym(str + "_xy", 'real');
end
