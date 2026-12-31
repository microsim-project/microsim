// Draws the Mermaid diagrams of a page, which mdBook leaves as code blocks.
//
// Only a page that has one loads Mermaid, as it is a few megabytes. Without a
// network, the diagram stays a code block.
(() => {
    // The hash is of this version: change the two together.
    const MERMAID = 'https://cdn.jsdelivr.net/npm/mermaid@13.0.0/dist/mermaid.min.js';
    const MERMAID_HASH = 'sha384-TxQHtmX41zT7+Usuq2Lc2q3Scx8O5jnvSSzQp9Gc4i6ikEsihcZ8gi3eLehP3b5F';

    const blocks = document.querySelectorAll('code.language-mermaid');
    if (blocks.length === 0) {
        return;
    }

    const diagrams = Array.from(blocks, code => {
        const element = document.createElement('div');
        element.className = 'diagram';
        return { element, block: code.closest('pre'), source: code.textContent };
    });

    const html = document.documentElement;
    const isDark = () => getComputedStyle(html).colorScheme === 'dark';
    let drawnDark = null;

    async function draw() {
        const dark = isDark();
        if (dark === drawnDark) {
            return;
        }
        drawnDark = dark;
        const colour = name => getComputedStyle(html).getPropertyValue(name).trim();
        mermaid.initialize({
            startOnLoad: false,
            theme: 'base',
            themeVariables: {
                darkMode: dark,
                // By name, as Mermaid measures the text with it.
                fontFamily: getComputedStyle(document.body).fontFamily,
                background: colour('--bg'),
                primaryColor: colour('--diagram-node'),
                primaryTextColor: colour('--fg'),
                primaryBorderColor: colour('--diagram-border'),
                lineColor: colour('--diagram-line'),
                clusterBkg: colour('--diagram-group'),
                clusterBorder: colour('--diagram-group-border'),
            },
        });
        for (const [index, { element, source }] of diagrams.entries()) {
            const { svg } = await mermaid.render(`diagram-${index}`, source);
            element.innerHTML = svg;
        }
    }

    const script = document.createElement('script');
    script.src = MERMAID;
    script.integrity = MERMAID_HASH;
    script.crossOrigin = 'anonymous';
    script.addEventListener('load', () => {
        for (const { element, block } of diagrams) {
            block.replaceWith(element);
        }
        // Mermaid needs the font to measure the text.
        document.fonts.ready.then(draw);
        // The theme is a class of the root element.
        new MutationObserver(draw).observe(html, { attributeFilter: ['class'] });
    });
    document.head.append(script);
})();
