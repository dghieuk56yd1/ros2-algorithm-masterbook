// MathJax 3 configuration for pymdownx.arithmatex (generic mode).
window.MathJax = {
  tex: {
    inlineMath: [["\\(", "\\)"]],
    displayMath: [["\\[", "\\]"]],
    processEscapes: true,
    processEnvironments: true,
    tags: "ams"
  },
  options: {
    ignoreHtmlClass: ".*|",
    processHtmlClass: "arithmatex"
  },
  startup: {
    // An inline formula wider than its paragraph gets a line of its own that scrolls (see extra.css).
    pageReady: () => MathJax.startup.defaultPageReady().then(() => {
      for (const e of document.querySelectorAll("span.arithmatex"))
        if (e.getBoundingClientRect().width > e.closest("p,li,td,th,dd,summary,div,h1,h2,h3,h4").clientWidth) e.classList.add("arithmatex--wide");
    })
  }
};
