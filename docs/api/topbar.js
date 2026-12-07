/*
 * unimux 文档交互层。
 *
 * 渐进式:文件缺失或执行失败时,页面仍按 doxygen 原生行为工作。
 * 不覆盖 doxygen 自带脚本的任何函数,只读 NAVTREE 与分片子索引,往 body 追加自己的节点。
 *
 *   1) 顶栏悬浮子菜单:与侧栏树同源(NAVTREE 顶层 + navtree.js 同款分片文件 core.js 等),
 *      所以展开的子项和侧栏一一对应,不硬编码任何页面清单;子项的子项按需懒加载。
 *   2) 窄屏抽屉:doxygen 自带页签在所有宽度都被隐藏,汉堡菜单会是空的,导航改由抽屉提供。
 *   3) 当前模块高亮:页面文件名精确匹配,匹配不到(类页/命名空间页/文件页)退回 #nav-path 面包屑。
 *   4) 搜索筛选下拉的选中态:doxygen 把选中标记写成 •,这里同步成 .is-selected 供 CSS 画单选点。
 */
(function () {
  'use strict';

  var doc = document;
  var OPEN_DELAY = 110;
  var CLOSE_DELAY = 220;

  /* ------------------------------------------------------------------ */
  /* 工具                                                                */
  /* ------------------------------------------------------------------ */

  function onReady(fn) {
    if (doc.readyState === 'loading') {
      doc.addEventListener('DOMContentLoaded', fn);
    } else {
      fn();
    }
  }

  function el(tag, cls) {
    var node = doc.createElement(tag);
    if (cls) node.className = cls;
    return node;
  }

  function fileOf(href) {
    if (!href) return '';
    var h = String(href);
    var cut = h.indexOf('?');
    if (cut >= 0) h = h.substring(0, cut);
    cut = h.indexOf('#');
    if (cut >= 0) h = h.substring(0, cut);
    return h.substring(h.lastIndexOf('/') + 1);
  }

  function hashOf(href) {
    var i = href ? String(href).indexOf('#') : -1;
    return i >= 0 ? String(href).substring(i) : '';
  }

  function currentFile() {
    var path = window.location.pathname || '';
    return path.substring(path.lastIndexOf('/') + 1).split('#')[0].split('?')[0];
  }

  var cachedRelPath = null;

  /* navtreedata.js 的 src 前缀就是 navtree.js 用的 relpath */
  function relPath() {
    if (cachedRelPath !== null) return cachedRelPath;
    var s = doc.querySelector('script[src$="navtreedata.js"]');
    var prefix = '';
    if (s) {
      var src = s.getAttribute('src') || '';
      var i = src.lastIndexOf('/');
      prefix = i >= 0 ? src.substring(0, i + 1) : '';
    }
    cachedRelPath = prefix;
    return prefix;
  }

  function resolveLink(link) {
    if (!link) return null;
    if (link.charAt(0) === '^') return link.substring(1);
    return relPath() + link;
  }

  function isCurrent(href) {
    if (!href) return false;
    if (fileOf(href) !== currentFile()) return false;
    var h = hashOf(href);
    return !h || h === (window.location.hash || '');
  }

  function varNameOf(key) {
    return key.substring(key.lastIndexOf('/') + 1).replace(/-/g, '_');
  }

  var indexCache = {};

  /* 与 navtree.js 的 getScript/getData 同一套规则:文件名 = key + '.js',变量名把 - 换成 _ */
  function loadIndex(key) {
    if (!key) return Promise.resolve(null);
    var name = varNameOf(key);
    if (window[name]) return Promise.resolve(window[name]);
    if (indexCache[key]) return indexCache[key];
    indexCache[key] = new Promise(function (resolve) {
      var s = doc.createElement('script');
      s.type = 'text/javascript';
      s.src = relPath() + key + '.js';
      s.onload = function () { resolve(window[name] || null); };
      s.onerror = function () { resolve(null); };
      doc.head.appendChild(s);
    });
    return indexCache[key];
  }

  /* node = [text, link, children];children 为 null / 数组 / 分片键字符串 */
  function childrenOf(node) {
    var data = node[2];
    if (data == null) return Promise.resolve(null);
    if (typeof data !== 'string') return Promise.resolve(data);
    return loadIndex(data).then(function (arr) {
      if (arr) node[2] = arr; /* 与 navtree.js 共享同一份数组,避免重复加载 */
      return arr || null;
    });
  }

  function isCoarsePointer() {
    return !!(window.matchMedia && window.matchMedia('(hover: none)').matches);
  }

  /* ------------------------------------------------------------------ */
  /* 子项渲染(悬浮菜单与抽屉共用)                                        */
  /* ------------------------------------------------------------------ */

  function collapseSiblings(item) {
    var parent = item.parentNode;
    if (!parent) return;
    Array.prototype.forEach.call(parent.children, function (sib) {
      if (sib === item || !sib.classList.contains('is-open')) return;
      sib.classList.remove('is-open');
      var toggle = sib.querySelector(':scope > .ux-menu-row .ux-menu-toggle');
      if (toggle) toggle.setAttribute('aria-expanded', 'false');
    });
  }

  /* flat:顶栏悬浮面板只展开一层,面板内部不再展开子项 */
  function buildItem(node, flat) {
    var li = el('li', 'ux-menu-item');
    var row = el('div', 'ux-menu-row');
    var text = node[0] || '';
    var href = resolveLink(node[1]);
    var link;

    if (href) {
      link = el('a', 'ux-menu-link');
      link.textContent = text;
      link.setAttribute('href', href);
      if (isCurrent(href)) link.classList.add('is-current');
    } else {
      link = el(flat ? 'span' : 'a', 'ux-menu-link ux-menu-link-nolink');
      link.textContent = text;
      if (!flat) link.setAttribute('href', 'javascript:void(0)');
    }
    row.appendChild(link);
    li.appendChild(row);

    if (flat || node[2] == null) return li;

    var toggle = el('button', 'ux-menu-toggle');
    toggle.type = 'button';
    toggle.setAttribute('aria-expanded', 'false');
    toggle.setAttribute('aria-label', '展开 ' + text);
    row.appendChild(toggle);

    var sub = el('div', 'ux-menu-sub');
    var inner = el('div', 'ux-menu-sub-inner');
    var list = el('ul', 'ux-menu-sublist');
    inner.appendChild(list);
    sub.appendChild(inner);
    li.appendChild(sub);

    var state = { loaded: false, loading: false };

    function expand() {
      if (li.classList.contains('is-open')) return;
      collapseSiblings(li);
      li.classList.add('is-open');
      toggle.setAttribute('aria-expanded', 'true');
      if (state.loaded || state.loading) return;
      state.loading = true;
      childrenOf(node).then(function (arr) {
        state.loading = false;
        if (!arr || !arr.length) {
          toggle.style.display = 'none';
          li.classList.remove('is-open');
          return;
        }
        state.loaded = true;
        arr.forEach(function (child) { list.appendChild(buildItem(child)); });
      });
    }

    function collapse() {
      if (!li.classList.contains('is-open')) return;
      li.classList.remove('is-open');
      toggle.setAttribute('aria-expanded', 'false');
    }

    toggle.addEventListener('click', function (e) {
      e.preventDefault();
      e.stopPropagation();
      if (li.classList.contains('is-open')) collapse(); else expand();
    });

    if (!href) {
      link.addEventListener('click', function (e) {
        e.preventDefault();
        expand();
      });
    }

    /* 桌面端悬停即展开,和侧栏树的手感一致;触屏不触发,避免和点击跳转打架 */
    var hoverTimer = null;
    li.addEventListener('mouseenter', function () {
      if (isCoarsePointer()) return;
      hoverTimer = window.setTimeout(expand, OPEN_DELAY);
    });
    li.addEventListener('mouseleave', function () {
      if (hoverTimer) window.clearTimeout(hoverTimer);
      hoverTimer = null;
    });

    return li;
  }

  /* ------------------------------------------------------------------ */
  /* 悬浮菜单面板                                                        */
  /* ------------------------------------------------------------------ */

  var panel = null;
  var activeChip = null;
  var openTimer = null;
  var closeTimer = null;

  function ensurePanel() {
    if (panel) return panel;
    panel = el('div', 'ux-menu');
    panel.setAttribute('aria-hidden', 'true');

    var head = el('div', 'ux-menu-head');
    head.appendChild(el('span', 'ux-menu-title'));
    head.appendChild(el('a', 'ux-menu-all'));
    var body = el('div', 'ux-menu-body');

    panel.appendChild(head);
    panel.appendChild(body);
    doc.body.appendChild(panel);

    panel.addEventListener('mouseenter', function () {
      if (closeTimer) window.clearTimeout(closeTimer);
      closeTimer = null;
    });
    panel.addEventListener('mouseleave', scheduleClose);
    return panel;
  }

  function positionPanel() {
    if (!panel || !activeChip) return;
    var rect = activeChip.getBoundingClientRect();
    var vw = window.innerWidth;
    var vh = window.innerHeight;
    var width = panel.offsetWidth;
    var left = Math.round(rect.left);
    if (left + width > vw - 8) left = vw - width - 8;
    if (left < 8) left = 8;
    var top = Math.round(rect.bottom + 8);
    panel.style.left = left + 'px';
    panel.style.top = top + 'px';
    panel.style.maxHeight = Math.max(220, vh - top - 12) + 'px';
    panel.style.setProperty('--ux-menu-origin', Math.round(rect.left + rect.width / 2 - left) + 'px 0px');
  }

  function openMenu(chip, node, rootNode) {
    if (openTimer) window.clearTimeout(openTimer);
    if (closeTimer) window.clearTimeout(closeTimer);
    openTimer = closeTimer = null;

    var p = ensurePanel();
    if (activeChip && activeChip !== chip) activeChip.setAttribute('aria-expanded', 'false');
    activeChip = chip;
    chip.setAttribute('aria-expanded', 'true');

    var title = p.querySelector('.ux-menu-title');
    var all = p.querySelector('.ux-menu-all');
    var body = p.querySelector('.ux-menu-body');
    title.textContent = (chip.textContent || '').trim();
    all.setAttribute('href', resolveLink(node[1]) || '#');
    all.textContent = node === rootNode ? '打开首页 →' : '打开概览 →';

    if (panel.__uxNode !== node) {
      panel.__uxNode = node;
      body.textContent = '';
      body.appendChild(el('div', 'ux-menu-loading'));
      childrenOf(node).then(function (arr) {
        if (panel.__uxNode !== node) return;
        body.textContent = '';
        if (!arr || !arr.length) {
          var empty = el('div', 'ux-menu-empty');
          empty.textContent = '这个页面没有子项';
          body.appendChild(empty);
        } else {
          var list = el('ul', 'ux-menu-list');
          arr.forEach(function (child) { list.appendChild(buildItem(child, true)); });
          body.appendChild(list);
        }
        positionPanel();
      });
    }

    p.classList.add('is-open');
    p.setAttribute('aria-hidden', 'false');
    positionPanel();
  }

  function closeMenu() {
    if (openTimer) window.clearTimeout(openTimer);
    if (closeTimer) window.clearTimeout(closeTimer);
    openTimer = closeTimer = null;
    if (activeChip) activeChip.setAttribute('aria-expanded', 'false');
    activeChip = null;
    if (panel) {
      panel.classList.remove('is-open');
      panel.setAttribute('aria-hidden', 'true');
    }
  }

  function scheduleClose() {
    if (closeTimer) window.clearTimeout(closeTimer);
    closeTimer = window.setTimeout(closeMenu, CLOSE_DELAY);
  }

  /* ------------------------------------------------------------------ */
  /* 窄屏抽屉                                                            */
  /* ------------------------------------------------------------------ */

  var drawer = null;
  var drawerBtn = null;

  function buildDrawer(rootNode) {
    var root = el('div', 'ux-drawer');
    root.id = 'ux-drawer';
    root.setAttribute('aria-hidden', 'true');

    var backdrop = el('div', 'ux-drawer-backdrop');
    var aside = el('aside', 'ux-drawer-panel');
    aside.setAttribute('role', 'dialog');
    aside.setAttribute('aria-modal', 'true');
    aside.setAttribute('aria-label', '文档导航');

    var head = el('div', 'ux-drawer-head');
    var title = el('span', 'ux-drawer-title');
    title.textContent = '文档导航';
    var close = el('button', 'ux-drawer-close');
    close.type = 'button';
    close.setAttribute('aria-label', '关闭导航');
    close.textContent = '\u00d7';
    head.appendChild(title);
    head.appendChild(close);

    var body = el('div', 'ux-drawer-body');
    var home = el('a', 'ux-drawer-home');
    var homeHref = resolveLink(rootNode[1]) || 'index.html';
    home.setAttribute('href', homeHref);
    home.textContent = '首页';
    if (isCurrent(homeHref)) home.classList.add('is-current');
    body.appendChild(home);

    var list = el('ul', 'ux-menu-list');
    body.appendChild(list);

    aside.appendChild(head);
    aside.appendChild(body);
    root.appendChild(backdrop);
    root.appendChild(aside);
    doc.body.appendChild(root);

    var filled = false;
    function fill() {
      if (filled) return;
      filled = true;
      childrenOf(rootNode).then(function (arr) {
        (arr || []).forEach(function (child) { list.appendChild(buildItem(child)); });
      });
    }

    backdrop.addEventListener('click', closeDrawer);
    close.addEventListener('click', closeDrawer);

    return { root: root, close: close, fill: fill };
  }

  function openDrawer() {
    if (!drawer) return;
    closeMenu();
    drawer.fill();
    drawer.root.classList.add('is-open');
    drawer.root.setAttribute('aria-hidden', 'false');
    doc.documentElement.classList.add('ux-drawer-open');
    if (drawerBtn) drawerBtn.setAttribute('aria-expanded', 'true');
    window.setTimeout(function () { drawer.close.focus(); }, 0);
  }

  function closeDrawer() {
    if (!drawer) return;
    drawer.root.classList.remove('is-open');
    drawer.root.setAttribute('aria-hidden', 'true');
    doc.documentElement.classList.remove('ux-drawer-open');
    if (drawerBtn) {
      drawerBtn.setAttribute('aria-expanded', 'false');
      drawerBtn.focus();
    }
  }

  /* ------------------------------------------------------------------ */
  /* 顶栏接线                                                            */
  /* ------------------------------------------------------------------ */

  function findNode(href, rootNode) {
    if (!rootNode) return null;
    var want = fileOf(href);
    if (!want) return null;
    if (rootNode[1] && fileOf(resolveLink(rootNode[1])) === want) return rootNode;
    var kids = rootNode[2];
    if (!Array.isArray(kids)) return null;
    for (var i = 0; i < kids.length; i++) {
      var kid = kids[i];
      if (kid && kid[1] && fileOf(resolveLink(kid[1])) === want) return kid;
    }
    return null;
  }

  function wireChips(rootNode) {
    var chips = doc.querySelectorAll('.ux-nav-link');
    Array.prototype.forEach.call(chips, function (chip) {
      var href = chip.getAttribute('href');
      if (!href || chip.classList.contains('ux-repo')) return;
      var node = findNode(href, rootNode);
      var caret = chip.querySelector('.ux-nav-caret');
      if (!node) {
        if (caret) caret.parentNode.removeChild(caret);
        return;
      }

      chip.setAttribute('aria-haspopup', 'true');
      chip.setAttribute('aria-expanded', 'false');

      chip.addEventListener('mouseenter', function () {
        if (isCoarsePointer()) return;
        if (closeTimer) window.clearTimeout(closeTimer);
        closeTimer = null;
        openTimer = window.setTimeout(function () { openMenu(chip, node, rootNode); }, OPEN_DELAY);
      });
      chip.addEventListener('mouseleave', scheduleClose);
      chip.addEventListener('focus', function () { openMenu(chip, node, rootNode); });
      chip.addEventListener('click', closeMenu);
      chip.addEventListener('keydown', function (e) {
        if (e.key === 'Escape') {
          closeMenu();
          chip.blur();
        }
      });
    });
  }

  function activate(link) {
    link.classList.add('ux-nav-link-active');
    link.classList.add('is-active');
  }

  function highlightCurrentModule() {
    var page = currentFile();
    var links = doc.querySelectorAll('.ux-nav-link');
    if (!links.length) return;

    var i;
    var matched = false;
    for (i = 0; i < links.length; i++) {
      var href = links[i].getAttribute('href') || '';
      if (page && fileOf(href) === page) {
        activate(links[i]);
        matched = true;
      }
    }
    if (matched) return;

    /* 面包屑形如 unimux > algorithm > OnlinePlanner:跳过项目根,取第一个与模块同名的层级 */
    var crumbs = doc.querySelectorAll('#nav-path a');
    for (i = 0; i < crumbs.length && !matched; i++) {
      var text = (crumbs[i].textContent || '').trim().toLowerCase();
      if (!text || text === 'unimux') continue;
      for (var j = 0; j < links.length; j++) {
        if ((links[j].textContent || '').trim().toLowerCase() === text) {
          activate(links[j]);
          matched = true;
          break;
        }
      }
    }
  }

  function wireRepoLink() {
    var repoUrl = (window.UNIMUX_DOC_REPO_URL || '').trim();
    var repoLink = doc.getElementById('ux-repo-link');
    if (!repoLink) return;
    if (repoUrl) {
      repoLink.setAttribute('href', repoUrl);
      repoLink.classList.add('ux-repo-visible');
    } else if (repoLink.parentNode) {
      repoLink.parentNode.removeChild(repoLink);
    }
  }

  /* ------------------------------------------------------------------ */
  /* 搜索筛选下拉:把 doxygen 写进 span.SelectionMark 的 • 同步成 class    */
  /* ------------------------------------------------------------------ */

  function syncSearchFilter() {
    var win = doc.getElementById('MSearchSelectWindow');
    if (!win) return;
    var items = win.querySelectorAll('a.SelectItem');
    Array.prototype.forEach.call(items, function (item) {
      var mark = item.querySelector('.SelectionMark');
      var text = mark ? (mark.textContent || '').replace(/\s+/g, '') : '';
      item.classList.toggle('is-selected', text === '\u2022');
    });
  }

  function watchSearchFilter() {
    var win = doc.getElementById('MSearchSelectWindow');
    if (!win) return;
    syncSearchFilter();
    if (!window.MutationObserver) return;
    new MutationObserver(syncSearchFilter).observe(win, {
      childList: true,
      subtree: true,
      characterData: true
    });
  }

  /* ------------------------------------------------------------------ */
  /* 侧栏宽度保护                                                        */
  /* ------------------------------------------------------------------ */

  /* 窄屏把侧栏移出视口后,navtree.js 的 constrainPanelWidths 仍会按视口宽度把
     doxygen_width 写窄(390px 视口会写成 83),回到宽屏侧栏只剩几十像素、树标签被挤没。
     这里在窄屏期间把偏好改回进入窄屏前的值;回到宽屏时把内联宽度一并改回去,
     交给 navtree.js 自己的 resize 处理。宽屏下不干预,拖分隔条照常生效。 */
  function guardSidebarWidth() {
    if (typeof Cookie === 'undefined' || !Cookie.readSetting || !Cookie.writeSetting) return;

    var saved = Cookie.readSetting('width', '') || '280';
    var isNarrow = function () { return window.innerWidth < 768; };
    var wasNarrow = isNarrow();

    var restore = function () {
      if (!isNarrow()) return;
      if (Cookie.readSetting('width', '') !== saved) Cookie.writeSetting('width', saved);
    };

    /* 本脚本在 head 里注册 DOMContentLoaded,早于 doxygen 的 initNavTree,
       所以这里的 resize 监听会先于 navtree.js 执行:先把内联宽度改回去,
       navtree.js 随后按新宽度重算。 */
    window.addEventListener('resize', function () {
      var narrow = isNarrow();
      if (wasNarrow && !narrow) {
        var side = doc.getElementById('side-nav');
        if (side) side.style.width = (parseInt(saved, 10) + 6) + 'px';
      }
      wasNarrow = narrow;
      if (narrow) {
        window.setTimeout(restore, 0);
      } else {
        window.setTimeout(function () {
          saved = Cookie.readSetting('width', '') || saved;
        }, 0);
      }
    });

    /* 初始就是窄屏时,navtree.js 在 DOMContentLoaded 里已经把偏好写窄,这里随后改回 */
    window.setTimeout(restore, 0);
  }

  /* ------------------------------------------------------------------ */
  /* 启动                                                                */
  /* ------------------------------------------------------------------ */

  onReady(function () {
    guardSidebarWidth();
    wireRepoLink();
    highlightCurrentModule();
    watchSearchFilter();

    var rootNode = (typeof NAVTREE !== 'undefined' && NAVTREE && NAVTREE[0]) ? NAVTREE[0] : null;
    if (!rootNode) return;

    wireChips(rootNode);

    drawerBtn = doc.getElementById('ux-drawer-btn');
    if (drawerBtn) {
      drawer = buildDrawer(rootNode);
      drawerBtn.addEventListener('click', function () {
        if (drawer.root.classList.contains('is-open')) closeDrawer(); else openDrawer();
      });
    }

    doc.addEventListener('click', function (e) {
      if (!panel || !panel.classList.contains('is-open')) return;
      if (panel.contains(e.target)) return;
      if (activeChip && activeChip.contains(e.target)) return;
      closeMenu();
    });

    doc.addEventListener('keydown', function (e) {
      if (e.key !== 'Escape') return;
      if (drawer && drawer.root.classList.contains('is-open')) {
        closeDrawer();
        return;
      }
      closeMenu();
    });

    window.addEventListener('resize', function () {
      if (panel && panel.classList.contains('is-open')) positionPanel();
    });
  });
})();
