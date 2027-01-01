// Lets the reader choose the version of the book, from a list in the menu bar,
// and links to the API documentation of the same version.
//
// The site has a folder for each version, next to versions.json, which
// scripts/site.sh writes. The list is loaded, as the book of a release is not
// built again and would not know of later ones. A book that is not on the site
// has no versions.json, and then no list.
(async () => {
    // Relative to the base, which only the page for a missing address sets.
    const book = new URL(path_to_root || '.', document.baseURI);
    const site = new URL('..', book);
    const current = book.pathname.split('/').at(-2);

    let latest, versions;
    try {
        const response = await fetch(new URL('versions.json', site));
        if (!response.ok) {
            return;
        }
        ({ latest, versions } = await response.json());
    } catch {
        return;
    }

    const here = location.pathname;
    if (!here.startsWith(book.pathname)) {
        // The page for a missing address, which is that of one version for all.
        // The book was once at the root, so the page may be in this version.
        const page = here.slice(site.pathname.length);
        if (!versions.includes(page.split('/')[0])) {
            location.replace(new URL(`./${page}${location.hash}`, book));
            return;
        }
    }

    // Opens this page in another version, or its first page if it has no such.
    async function open(version) {
        const front = new URL(`${version}/`, site);
        const page = new URL(`./${here.slice(book.pathname.length)}`, front);
        const exists = here.startsWith(book.pathname)
            && await fetch(page, { method: 'HEAD' }).then(({ ok }) => ok, () => false);
        location.assign(exists ? page.href + location.hash : front);
    }

    const select = document.createElement('select');
    select.className = 'versions';
    select.title = 'Version';
    select.ariaLabel = 'Version';
    select.autocomplete = 'off';
    for (const version of versions) {
        select.add(new Option(version, version, false, version === current));
    }
    select.addEventListener('change', () => open(select.value));
    // The book has shortcuts on letters, which also choose from a list.
    select.addEventListener('keydown', event => event.stopPropagation());
    // Going back may show the page as it was left, with the other version.
    window.addEventListener('pageshow', () => {
        select.value = current;
    });
    const api = document.createElement('a');
    api.className = 'api';
    api.href = new URL('rustdoc/index.html', book);
    api.title = 'API documentation';
    api.textContent = 'API';
    document.querySelector('.right-buttons').prepend(select, api);

    if (latest && latest !== current) {
        const link = document.createElement('a');
        link.href = new URL(`${latest}/`, site);
        link.textContent = latest;
        link.addEventListener('click', event => {
            if (!event.ctrlKey && !event.metaKey && !event.shiftKey) {
                event.preventDefault();
                open(latest);
            }
        });
        const notice = document.createElement('p');
        notice.className = 'version-notice';
        const what = current === 'main' ? 'the development version' : current;
        notice.append(`This is the documentation of ${what}. The latest release is `, link, '.');
        document.querySelector('.content main').prepend(notice);
    }
})();
