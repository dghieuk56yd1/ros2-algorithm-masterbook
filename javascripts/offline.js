// Opened from a folder (file://), a link to a page's folder would show its list of files. A web server adds index.html, here we do.
if (location.protocol === "file:")
  for (const a of document.querySelectorAll("a[href]")) {
    const u = new URL(a.href, location.href);
    if (u.protocol === "file:" && u.pathname.endsWith("/")) { u.pathname += "index.html"; a.href = u.href; }
  }
