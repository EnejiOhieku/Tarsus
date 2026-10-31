for mod in ['Part', 'Mesh', 'MeshPart', 'ReverseEngineering', 'Surface', 'Points', 'BOPTools']:
    try:
        m = __import__(mod)
        items = [x for x in dir(m) if not x.startswith('_')][:15]
        print('Module ' + mod + ': available, dir=' + str(items))
    except Exception as e:
        print('Module ' + mod + ': not available (' + str(e) + ')')
