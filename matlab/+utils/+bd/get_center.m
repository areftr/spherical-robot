function pos = get_center(bpos)
        pos = [
            (bpos(3) - bpos(1))/2 + bpos(1);
        (bpos(4) - bpos(2))/2 + bpos(2)];
end

